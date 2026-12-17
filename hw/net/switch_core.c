/*
 * Platform-independent Ethernet switch forwarding core
 *
 * See switch_core.h for a description.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "net/eth.h"
#include "hw/net/switch_core.h"

/* -----------------------------------------------------------------
 * 802.1Q helper: remove a 4-byte VLAN tag (TPID 0x8100)
 * ----------------------------------------------------------------- */
static size_t switch_core_remove_vlan_tag(const uint8_t *buf, size_t size,
                                          uint8_t *out, size_t out_cap)
{
    if (size < 18 || size - 4 > out_cap) {
        return 0;
    }
    if (buf[12] != 0x81 || buf[13] != 0x00) {
        return 0;   /* not a tagged frame */
    }
    memcpy(out, buf, 12);
    memcpy(out + 12, buf + 16, size - 16);
    return size - 4;
}

/* -----------------------------------------------------------------
 * Port eligibility for TX (forwarding)
 * ----------------------------------------------------------------- */
static bool switch_core_port_can_tx(const SwitchCore *c, uint8_t i)
{
    if (i >= c->num_ports) {
        return false;
    }
    return c->ports[i].nic && c->ports[i].enabled &&
           c->ports[i].link_up &&
           c->ports[i].stp_state == SWITCH_CORE_STP_FORWARDING;
}

/* -----------------------------------------------------------------
 * VLAN member lookup
 *
 * Return the member-port mask for a VID from the VLAN table.  If the VLAN
 * has no entry (e.g. before the driver populates the table), flood to all
 * enabled ports, matching the hardware's default flooding behaviour.
 * ----------------------------------------------------------------- */
static uint16_t switch_core_vlan_members(const SwitchCore *c, uint16_t vid)
{
    uint16_t m = c->vlan_member[vid];
    uint16_t all = 0;
    uint8_t i;

    if (m != 0) {
        return m;
    }
    for (i = 0; i < c->num_ports; i++) {
        if (c->ports[i].enabled) {
            all |= (1u << i);
        }
    }
    return all;
}

static bool switch_core_port_in_vlan(const SwitchCore *c, uint8_t port,
                                     uint16_t vid)
{
    uint16_t m = c->vlan_member[vid];

    if (m != 0) {
        return (m & (1u << port)) != 0;
    }
    return c->ports[port].enabled;
}

/* Return whether `port` is a *tagged* member of the given VLAN.  When the
 * tag mode lives in the VLAN table (vlan_tag_in_vtu), this is per-(port,
 * VLAN): a port may be tagged in one VLAN and untagged in another (hybrid).
 * Otherwise the tag mode is a single per-port value. */
static bool switch_core_port_tagged_in(const SwitchCore *c, uint8_t port,
                                       uint16_t vid)
{
    if (c->vlan_tag_in_vtu) {
        return (c->vlan_tagged[vid] & (1u << port)) != 0;
    }
    return c->ports[port].tagged;
}

/* -----------------------------------------------------------------
 * Frame egress to a single destination port
 *
 *  - tagged destination: keep an existing 802.1Q tag, or insert one with
 *    the frame's VID for untagged ingress.
 *  - untagged destination: strip the 802.1Q tag, or pass through if the
 *    frame is already untagged.
 * The CPU port is just another member; delivery goes through the platform's
 * cpu_rx callback.  External members are sent on their NIC.
 * ----------------------------------------------------------------- */
static void switch_core_egress(SwitchCore *c, SwitchCorePort *port,
                               const uint8_t *buf, size_t size, uint16_t vid,
                               uint8_t src_port)
{
    const uint8_t *out = buf;
    size_t flen = size;
    uint8_t scratch[SWITCH_CORE_MAX_FRAME];
    bool dst_tagged = switch_core_port_tagged_in(c, port->port_id, vid);

    if (dst_tagged) {
        if (size >= 16 && buf[12] == 0x81 && buf[13] == 0x00) {
            /* Already tagged: forward in place, no copy. */
        } else {
            /* Untagged ingress: insert an 802.1Q tag with the VLAN's VID.
             * (4-byte insertion can't be done in place, so use scratch.) */
            if (size + 4 > SWITCH_CORE_MAX_FRAME) {
                return;
            }
            memcpy(scratch, buf, 12);
            scratch[12] = 0x81; scratch[13] = 0x00;
            scratch[14] = vid >> 8; scratch[15] = vid & 0xff;
            memcpy(scratch + 16, buf + 12, size - 12);
            out = scratch;
            flen = size + 4;
        }
    } else {
        if (size >= 16 && buf[12] == 0x81 && buf[13] == 0x00) {
            /* Tagged ingress: strip the 802.1Q tag. */
            flen = switch_core_remove_vlan_tag(buf, size, scratch,
                                               sizeof(scratch));
            if (flen == 0) {
                flen = size;
                out = buf;
            } else {
                out = scratch;
            }
        } else {
            /* Already untagged: forward in place, no copy. */
        }
    }

    if (port->port_id == c->cpu_port_id) {
        if (port->enabled && port->link_up &&
            port->stp_state == SWITCH_CORE_STP_FORWARDING && c->cpu_rx) {
            c->cpu_rx(c->cpu_rx_opaque, out, flen, src_port);
        }
    } else if (switch_core_port_can_tx(c, port->port_id)) {
        qemu_send_packet(qemu_get_queue(port->nic), out, flen);
        port->tx_packets++;
        port->tx_bytes += flen;
    }
}

void switch_core_forward(SwitchCore *c, uint8_t src_port,
                         const uint8_t *buf, size_t size)
{
    uint16_t vid, members;
    uint8_t i;
    bool tagged_ingress;

    if (size < sizeof(struct eth_header) || size > SWITCH_CORE_MAX_FRAME) {
        return;
    }
    if (src_port >= c->num_ports) {
        return;
    }

    tagged_ingress = (size >= 16 && buf[12] == 0x81 && buf[13] == 0x00);

    /* Determine the frame's VID: use the 802.1Q tag if present, otherwise
     * the source port's PVID (untagged/access-port ingress). */
    if (tagged_ingress) {
        vid = (buf[14] << 8) | buf[15];
    } else {
        vid = c->ports[src_port].pvid;
    }

    /* Both tagged and untagged ingress must come from a member of the
     * frame's VLAN; tagged ingress additionally requires a tagged member
     * (access ports reject tagged traffic not on a tagged trunk). */
    if (!switch_core_port_in_vlan(c, src_port, vid)) {
        return;
    }
    if (tagged_ingress && !switch_core_port_tagged_in(c, src_port, vid)) {
        return;
    }

    members = switch_core_vlan_members(c, vid);
    /* Port-matrix isolation: a programmed mask drops the destinations the
     * ingress port is not allowed to reach. */
    if (c->ports[src_port].fwd_mask) {
        members &= c->ports[src_port].fwd_mask;
    }

    /* Port-based VLAN forwarding: deliver the frame to every member port of
     * the frame's VLAN (except the source), tagging or stripping the 802.1Q
     * tag on egress according to each destination port's tagged/untagged
     * membership.  The CPU port is just another member. */
    for (i = 0; i < c->num_ports; i++) {
        if (i == src_port || !(members & (1u << i))) {
            continue;
        }
        switch_core_egress(c, &c->ports[i], buf, size, vid, src_port);
    }
}

void switch_core_forward_ports(SwitchCore *c, uint16_t tx_portmask,
                               const uint8_t *buf, size_t size)
{
    uint8_t i;

    if (size < sizeof(struct eth_header) || size > SWITCH_CORE_MAX_FRAME) {
        return;
    }
    if (tx_portmask == 0) {
        return;
    }
    /* The CPU explicitly selects the destination physical ports; deliver to
     * each without VLAN member lookup.  Tagged/untagged egress behaviour is
     * still applied per destination port (untagged access ports strip the
     * CPU's 802.1Q tag, tagged trunk ports keep it). */
    if (c->ports[c->cpu_port_id].fwd_mask) {
        tx_portmask &= c->ports[c->cpu_port_id].fwd_mask;
    }
    for (i = 0; i < c->num_ports; i++) {
        if (i == c->cpu_port_id || !(tx_portmask & (1u << i))) {
            continue;
        }
        if (switch_core_port_can_tx(c, i)) {
            switch_core_egress(c, &c->ports[i], buf, size,
                               c->ports[i].pvid, c->cpu_port_id);
        }
    }
}

void switch_core_init(SwitchCore *c, uint8_t num_ports, uint8_t cpu_port_id,
                      bool vlan_tag_in_vtu)
{
    uint8_t i;

    memset(c, 0, sizeof(*c));
    if (num_ports > SWITCH_CORE_MAX_PORTS) {
        num_ports = SWITCH_CORE_MAX_PORTS;
    }
    c->num_ports      = num_ports;
    c->cpu_port_id    = cpu_port_id;
    c->vlan_tag_in_vtu = vlan_tag_in_vtu;
    c->enabled        = true;
    c->ports          = g_new0(SwitchCorePort, num_ports);
    for (i = 0; i < num_ports; i++) {
        c->ports[i].owner   = c;
        c->ports[i].port_id = i;
    }
}

void switch_core_set_port(SwitchCore *c, uint8_t port, bool enabled,
                          bool link_up, uint16_t pvid, bool tagged)
{
    SwitchCorePort *p;

    if (port >= c->num_ports) {
        return;
    }
    p = &c->ports[port];
    p->enabled = enabled;
    p->link_up = link_up;
    p->pvid    = pvid;
    p->tagged  = tagged;
}

void switch_core_set_vlan(SwitchCore *c, uint16_t vid, uint16_t member,
                          uint16_t tagged)
{
    if (vid >= 4096) {
        return;
    }
    c->vlan_member[vid] = member;
    c->vlan_tagged[vid] = tagged & member;
}

void switch_core_flush_vlans(SwitchCore *c)
{
    memset(c->vlan_member, 0, sizeof(c->vlan_member));
    memset(c->vlan_tagged, 0, sizeof(c->vlan_tagged));
}

void switch_core_set_stp(SwitchCore *c, uint8_t port, uint8_t state)
{
    if (port >= c->num_ports) {
        return;
    }
    c->ports[port].stp_state = state;
}

void switch_core_set_port_matrix(SwitchCore *c, uint8_t port, uint16_t mask)
{
    if (port >= c->num_ports) {
        return;
    }
    c->ports[port].fwd_mask = mask;
}

/* -----------------------------------------------------------------
 * Receive callback from QEMU net backend (external port -> switch)
 * ----------------------------------------------------------------- */
ssize_t switch_core_nic_receive(NetClientState *nc, const uint8_t *buf,
                                size_t size)
{
    SwitchCorePort *port = qemu_get_nic_opaque(nc);
    SwitchCore *c = port->owner;

    port->rx_packets++;
    port->rx_bytes += size;

    if (c->enabled && port->link_up) {
        switch_core_forward(c, port->port_id, buf, size);
    }
    return size;
}

/* -----------------------------------------------------------------
 * NetClientInfo for external ports (shared across platforms)
 * ----------------------------------------------------------------- */
static NetClientInfo switch_core_net_info = {
    .type    = NET_CLIENT_DRIVER_NIC,
    .size    = sizeof(NICState),
    .receive = switch_core_nic_receive,
};

bool switch_core_bind_backend(SwitchCore *c, uint8_t port,
                              NetClientState *nc, Error **errp)
{
    if (!c || port >= c->num_ports) {
        error_setg(errp, "switch has no port %u", port);
        return false;
    }
    c->ports[port].nic_conf.peers.ncs[0] = nc;
    c->ports[port].nic_conf.peers.queues = 1;
    return true;
}

void switch_core_create_port_nics(SwitchCore *c, const char *device_type,
                                  const char *name_fmt,
                                  MemReentrancyGuard *guard)
{
    for (uint8_t i = 0; i < c->num_ports; i++) {
        SwitchCorePort *port = &c->ports[i];
        g_autofree char *nic_name = NULL;

        if (i == c->cpu_port_id) {
            continue;   /* the CPU port is handled by the GMAC */
        }
        nic_name = g_strdup_printf(name_fmt, i);
        qemu_macaddr_default_if_unset(&port->nic_conf.macaddr);
        port->nic = qemu_new_nic(&switch_core_net_info, &port->nic_conf,
                                 device_type, nic_name, guard, port);
    }
}
