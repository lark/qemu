/*
 * Platform-independent Ethernet switch forwarding core
 *
 * Shared data plane (port table, VLAN members, 802.1Q tag add/strip,
 * external-port NICs and the CPU-port delivery callback) used by both the
 * Atheros integrated switches (ath79-eth) and the Realtek RTL9607C switch
 * core (rtl9607c_switch).  Platform-specific register/MDIO layers live in each
 * device; the forwarding semantics live here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_SWITCH_CORE_H
#define HW_NET_SWITCH_CORE_H

#include "net/net.h"

/* Maximum Ethernet frame size forwarded by the core. */
#define SWITCH_CORE_MAX_FRAME  2048
/* Maximum number of switch ports; VLAN port masks are 16 bits wide. */
#define SWITCH_CORE_MAX_PORTS  16

/* STP port state that allows forwarding (IEEE 802.1D "forwarding"). */
#define SWITCH_CORE_STP_FORWARDING 4

typedef struct SwitchCore SwitchCore;

/* A single switch port: state needed for the forwarding decision plus the
 * NIC used to reach the outside world (NULL for the CPU port). */
typedef struct SwitchCorePort {
    SwitchCore *owner;      /* back-pointer, used by the NIC receive path */
    uint8_t  port_id;

    bool     enabled;
    bool     link_up;
    uint8_t  speed;         /* port speed code: 0=10M, 1=100M, 2=1000M */
    bool     autoneg;
    uint16_t pvid;
    /* Per-port egress tagging: true if this port is a *tagged* (trunk)
     * member of its VLAN, false if it is an *untagged* (access) member.
     * On egress a tagged port keeps/adds the 802.1Q tag, an untagged port
     * strips it.  Used when the tag mode is a single per-port value
     * (non-VTU switches); ignored when vlan_tag_in_vtu is set. */
    bool     tagged;
    uint8_t  stp_state;     /* STP state, 4 = forwarding */
    /* Egress ports this port may forward to ("port matrix" isolation).
     * 0 means unrestricted, which is the reset value of every platform. */
    uint16_t fwd_mask;

    uint64_t tx_bytes, rx_bytes;
    uint64_t tx_packets, rx_packets;

    NICState *nic;
    NICConf   nic_conf;
} SwitchCorePort;

struct SwitchCore {
    uint8_t  num_ports;
    uint8_t  cpu_port_id;   /* switch port wired to the GMAC CPU port */
    bool     enabled;       /* master switch enable (gates external ingress) */

    SwitchCorePort *ports;

    /* Per-VLAN member/tagged port masks, indexed by 12-bit VID.
     * member==0 means the VLAN is not present (flood to enabled ports).
     * tagged is a subset of member: which members egress tagged in this
     * VLAN (hybrid).  Ignored when vlan_tag_in_vtu is false. */
    uint16_t vlan_member[4096];
    uint16_t vlan_tagged[4096];

    /* True if per-VLAN egress tagging is encoded in the VLAN table
     * (QCA8K-style VTU).  False if the tag mode is a single per-port
     * value (AR934x-style PORT_CTRL). */
    bool vlan_tag_in_vtu;

    /* CPU-port delivery callback (platform wired): forwards a frame that
     * must reach the CPU (e.g. into the GMAC RX ring).  src_port is the
     * switch port the frame was received on (used by platforms that route
     * RX by source port, e.g. the RTL8686 GMAC writes it into
     * opts3.src_port_num). */
    void (*cpu_rx)(void *opaque, const uint8_t *buf, size_t len,
                   uint8_t src_port);
    void *cpu_rx_opaque;
};

/* Allocate and initialise the port array.  num_ports is the size of the
 * backing array; the actual enabled port count may be lowered later by
 * setting c->num_ports directly.  cpu_port_id may be overwritten by QOM
 * properties after init. */
void switch_core_init(SwitchCore *c, uint8_t num_ports, uint8_t cpu_port_id,
                      bool vlan_tag_in_vtu);

/* Configuration entry points (platform register/MTD layers call these). */
void switch_core_set_port(SwitchCore *c, uint8_t port, bool enabled,
                          bool link_up, uint16_t pvid, bool tagged);
void switch_core_set_vlan(SwitchCore *c, uint16_t vid, uint16_t member,
                          uint16_t tagged);
void switch_core_flush_vlans(SwitchCore *c);
/* Set the STP state of one port; only SWITCH_CORE_STP_FORWARDING lets
 * frames out of the port. */
void switch_core_set_stp(SwitchCore *c, uint8_t port, uint8_t state);

/* Restrict which ports @port may forward to.  mask is a set of switch port
 * ids; 0 removes the restriction.  Frames are dropped when the destination
 * is a member of the frame's VLAN but not of this mask. */
void switch_core_set_port_matrix(SwitchCore *c, uint8_t port, uint16_t mask);

/* Forward a frame received on src_port (a switch port id) to the other
 * ports according to VLAN/link/STP rules.  Used by both the external-port
 * netdev receive path and the GMAC TX path (src_port = CPU port). */
void switch_core_forward(SwitchCore *c, uint8_t src_port,
                         const uint8_t *buf, size_t size);

/* Forward a frame from the CPU port to an explicit set of destination
 * switch ports (the Realtek tx_portmask semantics: the CPU lists the
 * physical ports to send to; no VLAN member lookup is performed).  Used
 * by the RTL8686 GMAC TX path. */
void switch_core_forward_ports(SwitchCore *c, uint16_t tx_portmask,
                               const uint8_t *buf, size_t size);

/* Receive callback for external-port NICs (NetClientInfo.receive).  The
 * NIC's opaque must be the corresponding SwitchCorePort. */
ssize_t switch_core_nic_receive(NetClientState *nc, const uint8_t *buf,
                                size_t size);

/* Attach a host netdev backend to an external port before its NIC is
 * created by switch_core_create_port_nics(). */
bool switch_core_bind_backend(SwitchCore *c, uint8_t port,
                              NetClientState *nc, Error **errp);

/* Create NICs for every external port (all but cpu_port_id), skipping the
 * CPU port.  name_fmt is a printf-style format taking the port id. */
void switch_core_create_port_nics(SwitchCore *c, const char *device_type,
                                  const char *name_fmt,
                                  MemReentrancyGuard *guard);

#endif /* HW_NET_SWITCH_CORE_H */
