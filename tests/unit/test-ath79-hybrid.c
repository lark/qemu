/*
 * Unit test for the S27 (AR8327/AR8337/S17Q) hybrid VLAN forwarding logic.
 *
 * These tests replicate the forwarding core of hw/net/ath79_eth.c
 * (ath79_eth_forward / ath79_eth_egress / ath79_eth_vlan_members /
 * ath79_eth_port_tagged_in) and drive it directly against an S27-family
 * switch state to verify hybrid mode: a single port may be a *tagged*
 * member of one VLAN and an *untagged* member of another.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <glib.h>

#define ATH79_MAX_FRAME 2048
#define ATH79_MAX_SWITCH_PORTS 8

/* ---- minimal mirror of hw/net/ath79_eth.h data structures ---- */

typedef struct ATH79EthFamilyInfo {
    const char *name;
    uint8_t     max_ports;
    uint32_t    max_vlans;
    bool        support_1g;
    bool        vlan_tag_in_vtu;
} ATH79EthFamilyInfo;

typedef struct ATH79VlanEntry {
    uint16_t member;   /* member port mask */
    uint16_t tagged;   /* tagged-member port mask (subset of member) */
} ATH79VlanEntry;

/* Per-test egress sink.  qemu_get_queue()/qemu_send_packet() are stubbed to
 * capture the frame that ath79_eth_egress() transmits on a port. */
typedef struct FakeNIC {
    uint8_t  frame[ATH79_MAX_FRAME];
    size_t   frame_len;
    int      send_count;
    bool     is_cpu;   /* if true, egress goes via ath79_gmac_cpu_receive() */
} FakeNIC;

typedef struct ATH79EthPort {
    uint8_t   port_id;
    bool      enabled;
    bool      link_up;
    uint16_t  pvid;
    bool      tagged;      /* AR934x-style per-port tag mode (unused for S27) */
    uint8_t   stp_state;
    FakeNIC  *nic;
} ATH79EthPort;

typedef struct ATH79EthState {
    const ATH79EthFamilyInfo *info;
    ATH79EthPort              ports[ATH79_MAX_SWITCH_PORTS];
    uint8_t                   num_ports;
    uint8_t                   cpu_port_id;
    ATH79VlanEntry            vlan_table[4096];
    FakeNIC                   cpu_gmac;
} ATH79EthState;


static void qemu_send_packet(void *queue, const uint8_t *buf, size_t size)
{
    FakeNIC *n = queue;
    if (size > ATH79_MAX_FRAME) {
        size = ATH79_MAX_FRAME;
    }
    memcpy(n->frame, buf, size);
    n->frame_len = size;
    n->send_count++;
}

/* CPU port egress sink (mirrors ath79_gmac_cpu_receive). */
static void ath79_gmac_cpu_receive(FakeNIC *cpu, const uint8_t *buf, size_t size)
{
    if (size > ATH79_MAX_FRAME) {
        size = ATH79_MAX_FRAME;
    }
    memcpy(cpu->frame, buf, size);
    cpu->frame_len = size;
    cpu->send_count++;
}

/* ---- forwarding core, verbatim from hw/net/ath79_eth.c ---- */

static size_t ath79_eth_remove_vlan_tag(const uint8_t *buf, size_t size,
                                        uint8_t *out, size_t out_cap)
{
    if (size < 18 || size - 4 > out_cap) {
        return 0;
    }
    if (buf[12] != 0x81 || buf[13] != 0x00) {
        return 0;
    }
    memcpy(out, buf, 12);
    memcpy(out + 12, buf + 16, size - 16);
    return size - 4;
}

static bool ath79_eth_port_can_tx(const ATH79EthState *s, uint8_t i)
{
    if (i >= s->num_ports) {
        return false;
    }
    return s->ports[i].nic && s->ports[i].enabled &&
           s->ports[i].link_up && s->ports[i].stp_state == 4;
}

static uint16_t ath79_eth_vlan_members(const ATH79EthState *s, uint16_t vid)
{
    uint16_t m = s->vlan_table[vid].member;
    uint16_t all = 0;
    uint8_t i;

    if (m != 0) {
        return m;
    }
    for (i = 0; i < s->num_ports; i++) {
        if (s->ports[i].enabled) {
            all |= (1u << i);
        }
    }
    return all;
}

static bool ath79_eth_port_tagged_in(const ATH79EthState *s, uint8_t port,
                                     uint16_t vid)
{
    if (s->info->vlan_tag_in_vtu) {
        return (s->vlan_table[vid].tagged & (1u << port)) != 0;
    }
    return s->ports[port].tagged;
}

static void ath79_eth_egress(ATH79EthState *s, ATH79EthPort *port,
                             const uint8_t *buf, size_t size, uint16_t vid)
{
    const uint8_t *out = buf;
    size_t flen = size;
    uint8_t scratch[ATH79_MAX_FRAME];
    bool dst_tagged = ath79_eth_port_tagged_in(s, port->port_id, vid);

    if (dst_tagged) {
        if (size >= 16 && buf[12] == 0x81 && buf[13] == 0x00) {
            /* Already tagged: forward in place, no copy. */
        } else {
            if (size + 4 > ATH79_MAX_FRAME) {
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
            flen = ath79_eth_remove_vlan_tag(buf, size, scratch, sizeof(scratch));
            if (flen == 0) {
                flen = size;
                out = buf;
            } else {
                out = scratch;
            }
        }
    }

    if (port->port_id == s->cpu_port_id) {
        if (s->cpu_gmac.is_cpu && port->enabled && port->link_up) {
            ath79_gmac_cpu_receive(&s->cpu_gmac, out, flen);
        }
    } else if (ath79_eth_port_can_tx(s, port->port_id)) {
        qemu_send_packet(qemu_get_queue(port->nic), out, flen);
    }
}

static void ath79_eth_forward(ATH79EthState *s, uint8_t src_port,
                              const uint8_t *buf, size_t size)
{
    uint16_t vid, members;
    uint8_t i;
    bool tagged_ingress;

    if (size < 14 || size > ATH79_MAX_FRAME) {
        return;
    }

    tagged_ingress = (size >= 16 && buf[12] == 0x81 && buf[13] == 0x00);

    if (tagged_ingress) {
        vid = (buf[14] << 8) | buf[15];
    } else {
        vid = s->ports[src_port].pvid;
    }

    if (tagged_ingress && !ath79_eth_port_tagged_in(s, src_port, vid)) {
        return;
    }

    members = ath79_eth_vlan_members(s, vid);

    for (i = 0; i < s->num_ports; i++) {
        if (i == src_port || !(members & (1u << i))) {
            continue;
        }
        ath79_eth_egress(s, &s->ports[i], buf, size, vid);
    }
}

/* ---- test helpers ---- */

static const ATH79EthFamilyInfo s27_family = {
    .name = "S27", .max_ports = 7, .max_vlans = 4096,
    .support_1g = true, .vlan_tag_in_vtu = true,
};

/* Build a minimal Ethernet frame (>= 14 bytes eth_header + payload).
 * eth[0..5]=dst, eth[6..11]=src, then a dummy ethertype at 12..13.
 * When vlan<4096, an 802.1Q tag is inserted after the MACs (bytes 12..15)
 * and the ethertype shifts to 16..17. */
static size_t make_frame(uint8_t *buf, uint16_t vlan)
{
    memset(buf, 0xAA, 12);   /* dummy MACs */
    if (vlan < 4096) {
        buf[12] = 0x81; buf[13] = 0x00;
        buf[14] = vlan >> 8; buf[15] = vlan & 0xff;
        buf[16] = 0x08; buf[17] = 0x00;   /* ethertype */
        return 18;
    }
    buf[12] = 0x08; buf[13] = 0x00;       /* ethertype */
    return 14;
}

static void init_state(ATH79EthState *s)
{
    memset(s, 0, sizeof(*s));
    s->info = &s27_family;
    s->num_ports = 7;
    s->cpu_port_id = 0;
    for (int i = 0; i < s->num_ports; i++) {
        s->ports[i].port_id = i;
        s->ports[i].enabled = true;
        s->ports[i].link_up = true;
        s->ports[i].stp_state = 4;
        s->ports[i].pvid = 1;
        s->ports[i].nic = NULL;
    }
}

/* Wire port i to a capture NIC (or to the CPU sink for the cpu port). */
static void wire_port(ATH79EthState *s, int i)
{
    if (i == s->cpu_port_id) {
        s->cpu_gmac.is_cpu = true;
    } else {
        s->ports[i].nic = g_new0(FakeNIC, 1);
    }
}

static int frame_vlan(const uint8_t *f, size_t n)
{
    if (n < 16 || f[12] != 0x81 || f[13] != 0x00) {
        return -1;   /* untagged */
    }
    return (f[14] << 8) | f[15];
}

/* Hybrid test: port 1 tagged in VLAN 100, port 2 tagged in VLAN 100,
 * port 3 untagged in VLAN 100.  A single source drives each scenario. */
static void test_hybrid_basic(void)
{
    ATH79EthState s;
    uint8_t f[ATH79_MAX_FRAME];
    size_t n;

    init_state(&s);
    /* CPU port 0: tagged member of VLAN 100 (management VLAN). */
    s.vlan_table[100].member = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3);
    s.vlan_table[100].tagged = (1u << 0) | (1u << 1) | (1u << 2);
    /* Port 3 is an untagged (access) member of VLAN 100. */
    wire_port(&s, 0); wire_port(&s, 1); wire_port(&s, 2); wire_port(&s, 3);

    /* Port 1 sends an untagged frame with PVID 100.  Expect ports 0,2 to
     * receive it TAGGED (VID 100) and port 3 to receive it UNTAGGED. */
    s.ports[1].pvid = 100;
    n = make_frame(f, 4096);            /* untagged */
    ath79_eth_forward(&s, 1, f, n);

    g_assert_cmpint(s.cpu_gmac.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.cpu_gmac.frame, s.cpu_gmac.frame_len), ==, 100);
    g_assert_cmpint(s.ports[2].nic->send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.ports[2].nic->frame, s.ports[2].nic->frame_len), ==, 100);
    g_assert_cmpint(s.ports[3].nic->send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.ports[3].nic->frame, s.ports[3].nic->frame_len), ==, -1);

    g_free(s.ports[1].nic);
    g_free(s.ports[2].nic);
    g_free(s.ports[3].nic);
}

/* Hybrid: port 3 is tagged in VLAN 200 but untagged in VLAN 100.
 * Verify a single port produces different egress tags per VLAN. */
static void test_hybrid_port_in_two_vlans(void)
{
    ATH79EthState s;
    uint8_t f[ATH79_MAX_FRAME];
    size_t n;

    init_state(&s);
    /* Port 3: tagged member of VLAN 200, untagged member of VLAN 100. */
    s.vlan_table[100].member = (1u << 0) | (1u << 3);
    s.vlan_table[100].tagged = (1u << 0);
    s.vlan_table[200].member = (1u << 0) | (1u << 3);
    s.vlan_table[200].tagged = (1u << 0) | (1u << 3);
    wire_port(&s, 0); wire_port(&s, 3);

    /* Untagged frame from port 3 with PVID 100 -> CPU (port 0) tagged 100. */
    s.ports[3].pvid = 100;
    n = make_frame(f, 4096);
    ath79_eth_forward(&s, 3, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.cpu_gmac.frame, s.cpu_gmac.frame_len), ==, 100);

    /* Tagged frame from port 3 (VID 200) -> CPU (port 0) tagged 200. */
    s.cpu_gmac.send_count = 0;
    n = make_frame(f, 200);
    ath79_eth_forward(&s, 3, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.cpu_gmac.frame, s.cpu_gmac.frame_len), ==, 200);

    /* Tagged frame from port 3 (VID 100) must be DROPPED: port 3 is not a
     * tagged member of VLAN 100 (access port in VLAN 100). */
    s.cpu_gmac.send_count = 0;
    n = make_frame(f, 100);
    ath79_eth_forward(&s, 3, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 0);

    g_free(s.ports[3].nic);
}

/* Access-port rule: a tagged frame on a port that is not a tagged member of
 * that VLAN is dropped.  And an untagged frame on the same access port uses
 * its PVID and is forwarded untagged to other access members. */
static void test_access_port_drops_tagged(void)
{
    ATH79EthState s;
    uint8_t f[ATH79_MAX_FRAME];
    size_t n;

    init_state(&s);
    /* Port 4: access (untagged) member of VLAN 50 only.  Port 5: tagged
     * member of VLAN 50.  CPU port 0: tagged member of VLAN 50. */
    s.vlan_table[50].member = (1u << 0) | (1u << 4) | (1u << 5);
    s.vlan_table[50].tagged = (1u << 0) | (1u << 5);
    wire_port(&s, 0); wire_port(&s, 4); wire_port(&s, 5);

    /* Tagged frame (VID 50) arriving on access port 4 -> dropped. */
    n = make_frame(f, 50);
    ath79_eth_forward(&s, 4, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 0);
    g_assert_cmpint(s.ports[5].nic->send_count, ==, 0);

    /* Untagged frame arriving on access port 4 (PVID 50) -> forwarded to
     * tagged members (CPU, port 5) with the tag inserted. */
    s.ports[4].pvid = 50;
    n = make_frame(f, 4096);
    ath79_eth_forward(&s, 4, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.cpu_gmac.frame, s.cpu_gmac.frame_len), ==, 50);
    g_assert_cmpint(s.ports[5].nic->send_count, ==, 1);
    g_assert_cmpint(frame_vlan(s.ports[5].nic->frame, s.ports[5].nic->frame_len), ==, 50);

    g_free(s.ports[4].nic);
    g_free(s.ports[5].nic);
}

/* Non-member ports never receive the frame. */
static void test_non_member_not_forwarded(void)
{
    ATH79EthState s;
    uint8_t f[ATH79_MAX_FRAME];
    size_t n;

    init_state(&s);
    /* VLAN 10: CPU port 0 and port 6 only.  Port 1 is not a member. */
    s.vlan_table[10].member = (1u << 0) | (1u << 6);
    s.vlan_table[10].tagged = (1u << 0) | (1u << 6);
    wire_port(&s, 0); wire_port(&s, 1); wire_port(&s, 6);

    s.ports[6].pvid = 10;
    n = make_frame(f, 4096);
    ath79_eth_forward(&s, 6, f, n);
    g_assert_cmpint(s.cpu_gmac.send_count, ==, 1);
    g_assert_cmpint(s.ports[1].nic->send_count, ==, 0);

    g_free(s.ports[1].nic);
    g_free(s.ports[6].nic);
}

int main(int argc, char *argv[])
{
    g_test_init(&argc, &argv, NULL);

    g_test_add_func("/ath79/hybrid/basic", test_hybrid_basic);
    g_test_add_func("/ath79/hybrid/port-in-two-vlans", test_hybrid_port_in_two_vlans);
    g_test_add_func("/ath79/hybrid/access-port-drops-tagged", test_access_port_drops_tagged);
    g_test_add_func("/ath79/hybrid/non-member-not-forwarded", test_non_member_not_forwarded);

    return g_test_run();
}
