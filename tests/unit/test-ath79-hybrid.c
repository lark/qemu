/*
 * Unit test for the hybrid VLAN forwarding logic in hw/net/switch_core.c.
 *
 * Drives the real SwitchCore implementation and verifies that a port can be
 * a tagged member of one VLAN and an untagged member of another.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <glib.h>
#include "hw/net/switch_core.h"

#define NUM_TEST_PORTS 8

typedef struct FakeNIC {
    uint8_t frame[SWITCH_CORE_MAX_FRAME];
    size_t frame_len;
    int send_count;
} FakeNIC;

static FakeNIC fake_nics[NUM_TEST_PORTS];
static FakeNIC cpu_nic;

static void fake_reset(void)
{
    memset(fake_nics, 0, sizeof(fake_nics));
    memset(&cpu_nic, 0, sizeof(cpu_nic));
}

/* Net backend stubs used by switch_core_egress(). */
NetClientState *qemu_get_queue(NICState *nic)
{
    return (NetClientState *)nic;
}

ssize_t qemu_send_packet(NetClientState *nc, const uint8_t *buf, int size)
{
    for (int i = 0; i < NUM_TEST_PORTS; i++) {
        if ((void *)nc == (void *)&fake_nics[i]) {
            size_t n = MIN((size_t)size, sizeof(fake_nics[i].frame));

            memcpy(fake_nics[i].frame, buf, n);
            fake_nics[i].frame_len = n;
            fake_nics[i].send_count++;
            return size;
        }
    }
    return size;
}

/* Linker stubs for the unused NIC-creation entry points. */
NICState *qemu_new_nic(NetClientInfo *info, NICConf *conf,
                       const char *model, const char *name,
                       MemReentrancyGuard *reentrancy_guard, void *opaque)
{
    return NULL;
}

void *qemu_get_nic_opaque(NetClientState *nc)
{
    return NULL;
}

void qemu_macaddr_default_if_unset(MACAddr *macaddr)
{
}

static void cpu_rx(void *opaque, const uint8_t *buf, size_t len,
                   uint8_t src_port)
{
    FakeNIC *cpu = opaque;
    size_t n = MIN(len, sizeof(cpu->frame));

    memcpy(cpu->frame, buf, n);
    cpu->frame_len = n;
    cpu->send_count++;
}

static void init_state(SwitchCore *s)
{
    fake_reset();
    switch_core_init(s, 7, 0, true);
    s->cpu_rx = cpu_rx;
    s->cpu_rx_opaque = &cpu_nic;
    for (int i = 0; i < s->num_ports; i++) {
        switch_core_set_port(s, i, true, true, 1, false);
        switch_core_set_stp(s, i, SWITCH_CORE_STP_FORWARDING);
        if (i != s->cpu_port_id) {
            s->ports[i].nic = (NICState *)&fake_nics[i];
        }
    }
}

static size_t make_frame(uint8_t *buf, uint16_t vlan)
{
    memset(buf, 0xAA, 12);
    if (vlan < 4096) {
        buf[12] = 0x81; buf[13] = 0x00;
        buf[14] = vlan >> 8; buf[15] = vlan & 0xff;
        buf[16] = 0x08; buf[17] = 0x00;
        return 18;
    }
    buf[12] = 0x08; buf[13] = 0x00;
    return 14;
}

static int frame_vlan(const uint8_t *f, size_t n)
{
    if (n < 16 || f[12] != 0x81 || f[13] != 0x00) {
        return -1;
    }
    return (f[14] << 8) | f[15];
}

static void test_hybrid_basic(void)
{
    SwitchCore s;
    uint8_t f[SWITCH_CORE_MAX_FRAME];
    size_t n;

    init_state(&s);
    switch_core_set_vlan(&s, 100,
                         (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3),
                         (1u << 0) | (1u << 1) | (1u << 2));
    s.ports[1].pvid = 100;

    n = make_frame(f, 4096);
    switch_core_forward(&s, 1, f, n);

    g_assert_cmpint(cpu_nic.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(cpu_nic.frame, cpu_nic.frame_len), ==, 100);
    g_assert_cmpint(fake_nics[2].send_count, ==, 1);
    g_assert_cmpint(frame_vlan(fake_nics[2].frame, fake_nics[2].frame_len),
                    ==, 100);
    g_assert_cmpint(fake_nics[3].send_count, ==, 1);
    g_assert_cmpint(frame_vlan(fake_nics[3].frame, fake_nics[3].frame_len),
                    ==, -1);
    g_free(s.ports);
}

static void test_hybrid_port_in_two_vlans(void)
{
    SwitchCore s;
    uint8_t f[SWITCH_CORE_MAX_FRAME];
    size_t n;

    init_state(&s);
    switch_core_set_vlan(&s, 100, (1u << 0) | (1u << 3), (1u << 0));
    switch_core_set_vlan(&s, 200, (1u << 0) | (1u << 3),
                         (1u << 0) | (1u << 3));
    s.ports[3].pvid = 100;

    n = make_frame(f, 4096);
    switch_core_forward(&s, 3, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(cpu_nic.frame, cpu_nic.frame_len), ==, 100);

    cpu_nic.send_count = 0;
    n = make_frame(f, 200);
    switch_core_forward(&s, 3, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(cpu_nic.frame, cpu_nic.frame_len), ==, 200);

    cpu_nic.send_count = 0;
    n = make_frame(f, 100);
    switch_core_forward(&s, 3, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 0);
    g_free(s.ports);
}

static void test_access_port_drops_tagged(void)
{
    SwitchCore s;
    uint8_t f[SWITCH_CORE_MAX_FRAME];
    size_t n;

    init_state(&s);
    switch_core_set_vlan(&s, 50, (1u << 0) | (1u << 4) | (1u << 5),
                         (1u << 0) | (1u << 5));

    n = make_frame(f, 50);
    switch_core_forward(&s, 4, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 0);
    g_assert_cmpint(fake_nics[5].send_count, ==, 0);

    s.ports[4].pvid = 50;
    n = make_frame(f, 4096);
    switch_core_forward(&s, 4, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 1);
    g_assert_cmpint(frame_vlan(cpu_nic.frame, cpu_nic.frame_len), ==, 50);
    g_assert_cmpint(fake_nics[5].send_count, ==, 1);
    g_assert_cmpint(frame_vlan(fake_nics[5].frame, fake_nics[5].frame_len),
                    ==, 50);
    g_free(s.ports);
}

static void test_non_member_not_forwarded(void)
{
    SwitchCore s;
    uint8_t f[SWITCH_CORE_MAX_FRAME];
    size_t n;

    init_state(&s);
    switch_core_set_vlan(&s, 10, (1u << 0) | (1u << 6),
                         (1u << 0) | (1u << 6));
    s.ports[6].pvid = 10;

    n = make_frame(f, 4096);
    switch_core_forward(&s, 6, f, n);
    g_assert_cmpint(cpu_nic.send_count, ==, 1);
    g_assert_cmpint(fake_nics[1].send_count, ==, 0);
    g_free(s.ports);
}

int main(int argc, char *argv[])
{
    g_test_init(&argc, &argv, NULL);

    g_test_add_func("/ath79/hybrid/basic", test_hybrid_basic);
    g_test_add_func("/ath79/hybrid/port-in-two-vlans",
                    test_hybrid_port_in_two_vlans);
    g_test_add_func("/ath79/hybrid/access-port-drops-tagged",
                    test_access_port_drops_tagged);
    g_test_add_func("/ath79/hybrid/non-member-not-forwarded",
                    test_non_member_not_forwarded);

    return g_test_run();
}
