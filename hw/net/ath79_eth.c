/*
 * Atheros AR7xxx/AR9xxx/QCA956x integrated Ethernet switch emulation
 *
 * Implements the register interface common to Atheros/Qualcomm integrated
 * switches on AR71xx / AR934x / QCA956x SoCs (AR8216, AR8229, S17, AR8327,
 * AR8337, S17Q).  The switch is accessed over the GMAC's MDIO bus using the
 * QCA8K/TP9343 "page + split address" protocol (see ath79_eth_mdio_read/
 * write), and the data plane (port table, VLAN forwarding, 802.1Q tag
 * management, external-port NICs) is handled by the shared SwitchCore
 * (switch_core.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "net/eth.h"
#include "hw/net/ath79_eth.h"
#include "hw/net/ath79_gmac.h"

/* AR934x/TP9343 built-in switch register map (see /lib/switch/tp9343_register
 * and Linux drivers/net/ethernet/atheros/ag71xx/ag71xx_ar7240.c). */
#define ATH79_PORT_STATUS_BASE   0x100   /* + i*0x100, bit8=link, bits0-1=speed, bit6=duplex */
#define ATH79_PORT_BASED_VLAN    0x008   /* AR934x PORT_VLAN1: PVID at bits 16-27 */

#define ATH79_MASK_CTRL_VERSION_S        8
#define ATH79_MASK_CTRL_VERSION_AR934X   0x02
#define ATH79_MASK_CTRL_SOFT_RESET       (1u << 31)

#define ATH79_REG_MDIO_CTRL              0x098
#define ATH79_MDIO_CTRL_REG_ADDR_S       16
#define ATH79_MDIO_CTRL_PHY_ADDR_S       21
#define ATH79_MDIO_CTRL_READ             (1u << 27)
#define ATH79_MDIO_CTRL_BUSY             (1u << 31)

/* AR934x switch MDIO access: a 32-bit switch register is reached by first
 * latching its high page into PHY 0x1f/reg 0x10, then reading/writing the
 * 16-bit halves at PHY (0x10 | r2), reg r1.  See ag71xx_ar7240.c. */
#define ATH79_MDIO_PAGE_PHY      0x1f
#define ATH79_MDIO_PAGE_REG      0x10

/* AR934x internal PHY identifiers (PHY ID1 / PHY ID2). */
#define ATH79_PHY_ID1            0x004d
#define ATH79_PHY_ID2            0xd042

/* AR934x VTU (VLAN translation unit) — regs 0x40 / 0x44.  The kernel driver
 * (ag71xx_ar7240.c) starts each op by waiting for ACTIVE (bit 3) to clear,
 * then issues a FLUSH / LOAD.  ACTIVE is cleared on completion so the driver's
 * poll succeeds, and maintain the VLAN->port-mask table used for forwarding. */
#define ATH79_REG_VTU              0x040
#define ATH79_REG_VTU_DATA         0x044
#define ATH79_VTU_OP_MASK          0x7
#define ATH79_VTU_OP_FLUSH         0x1
#define ATH79_VTU_OP_LOAD          0x2
#define ATH79_VTU_ACTIVE           (1u << 3)
#define ATH79_VTU_VID_S            16
#define ATH79_VTU_VID_M            0xfff

/* QCA8K (AR8327/AR8337/S17Q) VTU — regs 0x610 (FUNC0) / 0x614 (FUNC1).
 * FUNC0 holds a 2-bit per-port egress mode (EG_MODE) field: KEEP/UNTAG/TAG/
 * NOT, which is what makes hybrid (per-VLAN-per-port tagged) possible.
 * FUNC1 carries the operation code and the VID.  See ar8327.h. */
#define ATH79_REG_VTU_FUNC0          0x610
#define ATH79_REG_VTU_FUNC1          0x614
#define ATH79_VTU_FUNC1_OP_M         0x7
#define ATH79_VTU_FUNC1_OP_FLUSH     0x1
#define ATH79_VTU_FUNC1_OP_LOAD      0x2
#define ATH79_VTU_FUNC1_VID_S        16
#define ATH79_VTU_FUNC1_VID_M        0xfff
#define ATH79_VTU_FUNC1_BUSY         (1u << 31)
#define ATH79_VTU_FUNC0_EG_MODE_S(_i) (4 + (_i) * 2)
#define ATH79_VTU_FUNC0_EG_MODE_M    0x3
#define ATH79_VTU_FUNC0_EG_MODE_TAG   2
#define ATH79_VTU_FUNC0_EG_MODE_NOT   3
#define ATH79_VTUDATA_MEMBER_M     0x3ff
#define ATH79_VTUDATA_VALID        (1u << 11)

/* -----------------------------------------------------------------
 * Family capability descriptors
 * ----------------------------------------------------------------- */
static const ATH79EthFamilyInfo ath79_eth_families[] = {
    [ATH79_ETH_AR8216] = {
        .name       = "AR8216",
        .max_ports  = 5,
        .max_vlans  = 16,
        .max_mac_entries = 1024,
        .support_1g = false,
        .support_mirror = false,
        .support_trunk  = false,
        .support_eee    = false,
        .num_queues_per_port = 2,
        .port_ctrl_offset   = 0x20,
        .reg_map_size       = 0x100,
    },
    [ATH79_ETH_AR8229] = {
        .name       = "AR8229",
        .max_ports  = 7,
        .max_vlans  = 4096,
        .max_mac_entries = 1024,
        .support_1g = false,
        .support_mirror = true,
        .support_trunk  = false,
        .support_eee    = false,
        .num_queues_per_port = 4,
        .port_ctrl_offset   = 0x20,
        .reg_map_size       = 0x200,
    },
    [ATH79_ETH_S17] = {
        .name       = "S17",
        .max_ports  = 7,
        /* AR934x built-in switch (ag71xx_ar7240.c): the driver caps the
         * VLAN table at AR7240_MAX_VLANS=16 (swdev->vlans=16).  Port tag
         * modes are per-port (KEEP/STRIP/ADD), so a port is either a tagged
         * trunk or an untagged access port — hybrid (tagged in some VLANs,
         * untagged in others) is not supported. */
        .max_vlans  = 16,
        .max_mac_entries = 2048,
        .support_1g = false,
        .support_mirror = true,
        .support_trunk  = false,
        .support_eee    = false,
        .num_queues_per_port = 4,
        .port_ctrl_offset   = 0x20,
        .reg_map_size       = 0x200,
    },
    [ATH79_ETH_AR8327] = {
        .name       = "AR8327",
        .max_ports  = 7,
        .max_vlans  = 4096,
        .max_mac_entries = 4096,
        .support_1g = true,
        .support_mirror = true,
        .support_trunk  = true,
        .support_eee    = true,
        .vlan_tag_in_vtu = true,
        .num_queues_per_port = 8,
        .port_ctrl_offset   = 0x30,
        .reg_map_size       = 0x300,
    },
    [ATH79_ETH_AR8337] = {
        .name       = "AR8337",
        .max_ports  = 7,
        .max_vlans  = 4096,
        .max_mac_entries = 4096,
        .support_1g = true,
        .support_mirror = true,
        .support_trunk  = true,
        .support_eee    = true,
        .vlan_tag_in_vtu = true,
        .num_queues_per_port = 8,
        .port_ctrl_offset   = 0x40,
        .reg_map_size       = 0x400,
    },
    [ATH79_ETH_S17Q] = {
        .name       = "S17Q",
        .max_ports  = 7,
        .max_vlans  = 4096,
        .max_mac_entries = 4096,
        .support_1g = true,
        .support_mirror = true,
        .support_trunk  = true,
        .support_eee    = true,
        .vlan_tag_in_vtu = true,
        .num_queues_per_port = 8,
        .port_ctrl_offset   = 0x40,
        .reg_map_size       = 0x400,
    },
};

/* -----------------------------------------------------------------
 * MDIO access (AR934x / TP9343 "page + split address" protocol)
 *
 * A 32-bit switch register (byte offset reg_addr) is reached by first
 * latching its "high" page into PHY 0x1f/reg 0x10, then reading/writing
 * the two 16-bit halves at PHY (0x10 | r2), reg r1.  See ag71xx_ar7240.c:
 *
 *     reg      = (reg_addr & ~3) >> 2;        word address
 *     phy_addr = 0x10 | ((reg >> 4) & 0x7);   r2 = reg[6:4]
 *     phy_reg  = (reg << 1) & 0x1e;           r1 = reg[3:0], even
 *     high     = (reg >> 7) & 0x1ff;          page, written to 0x1f/0x10
 *
 * The low half is reg[reg_off], the high half reg[reg_off + 2].
 * ----------------------------------------------------------------- */
static bool ath79_eth_mdio_dec(ATH79EthState *s, uint32_t phy, uint32_t reg,
                               uint32_t *reg_off)
{
    uint32_t r2, reg_word;

    if (!(phy & 0x10)) {
        return false;
    }
    r2 = phy & 0x7;
    reg_word = ((s->mdio_page & 0x1ff) << 7) | (r2 << 4) | (reg >> 1);
    *reg_off = (reg_word << 2) | ((reg & 1) << 1);
    return true;
}

/* Internal PHY register file of the switch's built-in MDIO controller
 * (switch reg 0x098).  The kernel's ar7240_probe() reads PHY 0 regs 2/3
 * (PHYSID1/PHYSID2) to identify the switch as an AR934x. */
static uint16_t ath79_eth_internal_phy_read(uint32_t pa, uint32_t ra)
{
    if (pa != 0) {
        return 0xffff;
    }
    switch (ra) {
    case 1:                     /* MII_BMSR: link status up */
        return 0x0004;
    case 2:                     /* MII_PHYSID1 */
        return ATH79_PHY_ID1;   /* 0x004d */
    case 3:                     /* MII_PHYSID2 */
        return ATH79_PHY_ID2;   /* 0xd042 */
    default:
        return 0x0000;
    }
}

/* Generate a live port-status word for a switch register offset in the
 * per-port status range (0x100 + i*0x100).  Returns true if handled. */
static bool ath79_eth_gen_port_status(ATH79EthState *s, uint32_t off,
                                      uint16_t *val)
{
    SwitchCore *c = &s->core;
    uint32_t ext;
    SwitchCorePort *p;

    if (off < ATH79_PORT_STATUS_BASE) {
        return false;
    }
    ext = (off - ATH79_PORT_STATUS_BASE) / 0x100;
    if ((off & 0xff) != 0 || ext >= c->num_ports) {
        return false;
    }
    p = &c->ports[ext];
    *val = 0;
    if (p->link_up) {
        *val |= (1 << 8);            /* link */
        *val |= (p->speed & 0x3);    /* speed: 1 = 100M */
        *val |= (1 << 6);            /* full duplex */
    }
    return true;
}

int ath79_eth_mdio_read(ATH79EthState *s, uint32_t phy, uint32_t reg,
                        uint16_t *val)
{
    uint32_t off;

    if (phy == ATH79_MDIO_PAGE_PHY && reg == ATH79_MDIO_PAGE_REG) {
        *val = 0;
        return 0;
    }
    if (!ath79_eth_mdio_dec(s, phy, reg, &off)) {
        return -1;
    }
    if (off >= s->reg_size) {
        *val = 0;
        return 0;
    }
    if (ath79_eth_gen_port_status(s, off, val)) {
        return 0;
    }

    /* Internal MDIO controller (switch reg 0x098): complete a pending read
     * command on demand so the kernel's ar7240sw_phy_read() sees the PHY
     * register data regardless of how the two 16-bit halves were written.
     * Clearing BUSY lets the driver's poll loop exit immediately. */
    if (off == ATH79_REG_MDIO_CTRL) {
        uint32_t cmd = ldl_le_p(&s->regs[ATH79_REG_MDIO_CTRL]);
        if (cmd & ATH79_MDIO_CTRL_BUSY) {
            uint32_t pa, ra, data;
            if (cmd & ATH79_MDIO_CTRL_READ) {
                pa = (cmd >> ATH79_MDIO_CTRL_PHY_ADDR_S) & 0x1f;
                ra = (cmd >> ATH79_MDIO_CTRL_REG_ADDR_S) & 0x1f;
                data = ath79_eth_internal_phy_read(pa, ra);
            } else {
                data = 0;
            }
            cmd = (cmd & ~0xffff) | (data & 0xffff);
            cmd &= ~ATH79_MDIO_CTRL_BUSY;
            stl_le_p(&s->regs[ATH79_REG_MDIO_CTRL], cmd);
        }
        /* fall through: return the low 16 bits (the PHY read data) */
    }
    memcpy(val, &s->regs[off], 2);
    return 0;
}

void ath79_eth_mdio_write(ATH79EthState *s, uint32_t phy, uint32_t reg,
                          uint16_t val)
{
    SwitchCore *c = &s->core;
    uint32_t off, ext;

    if (phy == ATH79_MDIO_PAGE_PHY && reg == ATH79_MDIO_PAGE_REG) {
        s->mdio_page = val;
        return;
    }
    if (!ath79_eth_mdio_dec(s, phy, reg, &off)) {
        return;
    }
    if (off >= s->reg_size) {
        return;
    }
    memcpy(&s->regs[off], &val, 2);

    /* Per-port registers live at PORT_BASE(i) = 0x100 + i*0x100
     * (AR934X_REG_PORT_BASE in ag71xx_ar7240.c), so hardware port i maps
     * directly to c->ports[i]. */
    if (off >= ATH79_PORT_STATUS_BASE && (off & 0xff) < 0x10) {
        ext = (off - ATH79_PORT_STATUS_BASE) / 0x100;
        if (ext < c->num_ports) {
            if ((off & 0xff) == ATH79_PORT_BASED_VLAN) {
                /* AR934x PORT_VLAN1 (offset 0x08): PVID in bits [27:16].
                 * The driver writes the high half first and the low half
                 * last, so on this low-half write both halves are valid. */
                uint32_t v1 = ldl_le_p(&s->regs[off]) |
                              (ldl_le_p(&s->regs[off + 2]) << 16);
                c->ports[ext].pvid = (v1 >> 16) & 0xfff;
            } else if ((off & 0xff) == 0x04) {
                /* AR934x PORT_CTRL (offset 0x04): VLAN_MODE at bits [9:8].
                 * ADD=2 means the port egresses tagged (trunk); STRIP=1
                 * means it egresses untagged (access). */
                uint32_t mode = (ldl_le_p(&s->regs[off]) >> 8) & 0x3;
                c->ports[ext].tagged = (mode == 2);
            }
        }
    }

    if (s->info->vlan_tag_in_vtu) {
        /* QCA8K (AR8327/AR8337/S17Q) VTU: a FUNC1 write with BUSY set
         * completes an op; FUNC0 holds the per-port egress mode that encodes
         * hybrid (per-VLAN) tagged/untagged membership.  See ar8327.c. */
        if (off == ATH79_REG_VTU_FUNC1) {
            uint32_t func1, op, vid, func0;
            func1 = ldl_le_p(&s->regs[ATH79_REG_VTU_FUNC1]) |
                    (ldl_le_p(&s->regs[ATH79_REG_VTU_FUNC1 + 2]) << 16);
            if (func1 & ATH79_VTU_FUNC1_BUSY) {
                op  = func1 & ATH79_VTU_FUNC1_OP_M;
                vid = (func1 >> ATH79_VTU_FUNC1_VID_S) &
                      ATH79_VTU_FUNC1_VID_M;
                if (op == ATH79_VTU_FUNC1_OP_FLUSH) {
                    switch_core_flush_vlans(c);
                } else if (op == ATH79_VTU_FUNC1_OP_LOAD) {
                    uint8_t i;
                    func0 = ldl_le_p(&s->regs[ATH79_REG_VTU_FUNC0]) |
                            (ldl_le_p(&s->regs[ATH79_REG_VTU_FUNC0 + 2]) << 16);
                    c->vlan_member[vid] = 0;
                    c->vlan_tagged[vid] = 0;
                    for (i = 0; i < c->num_ports; i++) {
                        uint32_t m = (func0 >> ATH79_VTU_FUNC0_EG_MODE_S(i)) &
                                     ATH79_VTU_FUNC0_EG_MODE_M;
                        if (m != ATH79_VTU_FUNC0_EG_MODE_NOT) {
                            c->vlan_member[vid] |= (1u << i);
                        }
                        if (m == ATH79_VTU_FUNC0_EG_MODE_TAG) {
                            c->vlan_tagged[vid] |= (1u << i);
                        }
                    }
                }
                func1 &= ~ATH79_VTU_FUNC1_BUSY;
                stl_le_p(&s->regs[ATH79_REG_VTU_FUNC1], func1);
            }
        }
    } else {
    /* AR934x VTU: the low 16-bit half write of the 32-bit VTU (reg 0x40)
     * completes an operation.  Clear ACTIVE so the driver's completion poll
     * succeeds, and maintain the VLAN->port-mask table used for forwarding. */
    if (off == ATH79_REG_VTU) {
        uint32_t vtu, op, vid, vd;

        vtu = ldl_le_p(&s->regs[ATH79_REG_VTU]) |
              (ldl_le_p(&s->regs[ATH79_REG_VTU + 2]) << 16);
        if (vtu & ATH79_VTU_ACTIVE) {
            op = vtu & ATH79_VTU_OP_MASK;
            vid = (vtu >> ATH79_VTU_VID_S) & ATH79_VTU_VID_M;
            if (op == ATH79_VTU_OP_FLUSH) {
                switch_core_flush_vlans(c);
            } else if (op == ATH79_VTU_OP_LOAD) {
                vd = ldl_le_p(&s->regs[ATH79_REG_VTU_DATA]) |
                     (ldl_le_p(&s->regs[ATH79_REG_VTU_DATA + 2]) << 16);
                switch_core_set_vlan(c, vid,
                    (vd & ATH79_VTUDATA_VALID) ? (vd & ATH79_VTUDATA_MEMBER_M) : 0,
                    0);   /* AR934x: per-port PORT_CTRL */
            }
            /* Operation completed: clear ACTIVE (bit 3). */
            vtu &= ~ATH79_VTU_ACTIVE;
            stl_le_p(&s->regs[ATH79_REG_VTU], vtu);
        }
    }
    }

    /* Internal MDIO controller (switch reg 0x098): a full 32-bit command is
     * assembled from the two 16-bit halves written here.  Completion of read
     * commands is performed on read (see ath79_eth_mdio_read). */

    /* MASK_CTRL (switch reg 0x00): a soft reset completes immediately, and
     * the AR934x version field is always reported. */
    if (off == 0x00) {
        uint32_t m = ldl_le_p(&s->regs[0x00]);
        m &= ~ATH79_MASK_CTRL_SOFT_RESET;
        m |= ATH79_MASK_CTRL_VERSION_AR934X << ATH79_MASK_CTRL_VERSION_S;
        stl_le_p(&s->regs[0x00], m);
    }
}

/* -----------------------------------------------------------------
 * CPU-port delivery callback (called by the shared forwarding core when a
 * frame must reach the CPU).  Delivers into the GMAC's RX DMA ring.
 * ----------------------------------------------------------------- */
static void ath79_eth_cpu_rx_cb(void *opaque, const uint8_t *buf, size_t len,
                                uint8_t src_port)
{
    ATH79EthState *s = ATH79_ETH(opaque);

    if (s->cpu_gmac) {
        ath79_gmac_cpu_receive(s->cpu_gmac, buf, len);
    }
}

/* -----------------------------------------------------------------
 * MAC aging timer callback
 * ----------------------------------------------------------------- */
static void ath79_eth_aging_timer_cb(void *opaque)
{
    ATH79EthState *s = ATH79_ETH(opaque);
    ATH79MacEntry *entry, *next;

    qemu_mutex_lock(&s->mac_lock);
    QTAILQ_FOREACH_SAFE(entry, &s->mac_table, node, next) {
        if (entry->is_static) {
            continue;
        }
        if (++entry->age_timer > s->aging_time_ms) {
            QTAILQ_REMOVE(&s->mac_table, entry, node);
            g_free(entry);
            s->mac_table_count--;
        }
    }
    qemu_mutex_unlock(&s->mac_lock);

    timer_mod(s->aging_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

/* -----------------------------------------------------------------
 * MMIO region read/write callbacks (legacy / kept for compatibility)
 * ----------------------------------------------------------------- */
static uint64_t ath79_eth_mmio_read(void *opaque, hwaddr addr,
                                    unsigned size)
{
    ATH79EthState *s = ATH79_ETH(opaque);
    uint64_t val = 0;

    if (addr >= s->reg_size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: out-of-bounds read at 0x%" HWADDR_PRIx "\n",
                      object_get_typename(OBJECT(s)), addr);
        return 0;
    }

    memcpy(&val, &s->regs[addr], MIN(size, s->reg_size - addr));
    return val;
}

static void ath79_eth_mmio_write(void *opaque, hwaddr addr,
                                 uint64_t val, unsigned size)
{
    ATH79EthState *s = ATH79_ETH(opaque);

    if (addr >= s->reg_size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: out-of-bounds write at 0x%" HWADDR_PRIx "\n",
                      object_get_typename(OBJECT(s)), addr);
        return;
    }

    memcpy(&s->regs[addr], &val, MIN(size, s->reg_size - addr));

    switch (addr) {
    case 0x00:
        s->core.enabled = val & 1;
        break;
    case 0x04:
        s->aging_time_ms = val & 0xFFFF;
        s->learning = !!(val & (1 << 16));
        break;
    default:
        break;
    }
}

static const MemoryRegionOps ath79_eth_mmio_ops = {
    .read  = ath79_eth_mmio_read,
    .write = ath79_eth_mmio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* -----------------------------------------------------------------
 * Resettable interface (three-phase reset)
 * ----------------------------------------------------------------- */
static void ath79_eth_reset_hold(Object *obj, ResetType type)
{
    ATH79EthState *s = ATH79_ETH(obj);
    SwitchCore *c = &s->core;
    ATH79MacEntry *entry, *next;

    memset(s->regs, 0, s->reg_size);
    /* Report the AR934x/TP9343 switch version so the kernel's ar7240_probe()
     * recognises the built-in switch (reg 0x00, bits [15:8] = 0x02). */
    stl_le_p(&s->regs[0x00],
             ATH79_MASK_CTRL_VERSION_AR934X << ATH79_MASK_CTRL_VERSION_S);
    c->enabled  = true;
    s->learning = true;
    s->aging_time_ms = 300;
    s->mdio_page = 0;

    for (uint8_t i = 0; i < c->num_ports; i++) {
        SwitchCorePort *port = &c->ports[i];
        port->enabled   = true;
        port->link_up   = true;
        port->speed     = s->info->support_1g
                          ? ATH79_PORT_SPEED_1000
                          : ATH79_PORT_SPEED_100;
        port->autoneg   = true;
        port->pvid      = 1;
        port->tagged    = false;
        port->stp_state = 4;
    }

    QTAILQ_FOREACH_SAFE(entry, &s->mac_table, node, next) {
        QTAILQ_REMOVE(&s->mac_table, entry, node);
        g_free(entry);
    }
    s->mac_table_count = 0;
}

/* -----------------------------------------------------------------
 * Object lifecycle: instance_init and realize
 * ----------------------------------------------------------------- */
static void ath79_eth_instance_init(Object *obj)
{
    ATH79EthState *s = ATH79_ETH(obj);
    QTAILQ_INIT(&s->mac_table);
    qemu_mutex_init(&s->mac_lock);
    /* Allocate the shared core's port array up-front so the machine can
     * attach -netdev backends to external ports (nic_conf) before realize. */
    switch_core_init(&s->core, ATH79_MAX_SWITCH_PORTS, 0, false);
}

static void ath79_eth_realize(DeviceState *dev, Error **errp)
{
    ATH79EthState *s = ATH79_ETH(dev);
    SwitchCore *c = &s->core;
    const ATH79EthFamilyInfo *info;

    if (s->family >= ATH79_ETH_MAX) {
        error_setg(errp, "Invalid switch family: %u", s->family);
        return;
    }
    info = &ath79_eth_families[s->family];
    s->info = info;

    /* Configure the shared forwarding core.  The port array was allocated in
     * instance_init (so the machine could attach -netdev backends before
     * realize); pin only the family-dependent parameters here. */
    c->num_ports = info->max_ports;
    if (c->num_ports > ATH79_MAX_SWITCH_PORTS) {
        c->num_ports = ATH79_MAX_SWITCH_PORTS;
    }
    c->vlan_tag_in_vtu = info->vlan_tag_in_vtu;
    s->reg_size  = 0x1000;
    s->regs = g_malloc0(s->reg_size);

    memory_region_init_io(&s->mmio, OBJECT(s), &ath79_eth_mmio_ops, s,
                          "ath79-eth-mmio", info->reg_map_size);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq);

    /* External port NICs — created by the shared core (not the CPU port). */
    switch_core_create_port_nics(c, object_get_typename(OBJECT(s)),
                                 "ath79-eth.port%d",
                                 &dev->mem_reentrancy_guard);

    /* Wire the CPU-port delivery path back to the GMAC RX ring. */
    c->cpu_rx       = ath79_eth_cpu_rx_cb;
    c->cpu_rx_opaque = s;

    s->aging_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                  ath79_eth_aging_timer_cb, s);
    timer_mod(s->aging_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

/* -----------------------------------------------------------------
 * QOM Properties
 * ----------------------------------------------------------------- */
static const Property ath79_eth_properties[] = {
    DEFINE_PROP_UINT8("family", ATH79EthState, family, ATH79_ETH_S17),
    DEFINE_PROP_UINT8("cpu-port", ATH79EthState, core.cpu_port_id, 0),
};

/* -----------------------------------------------------------------
 * Class initialization
 * ----------------------------------------------------------------- */
static void ath79_eth_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->bus_type = TYPE_SYSTEM_BUS;
    dc->realize = ath79_eth_realize;
    device_class_set_props(dc, ath79_eth_properties);
    rc->phases.hold = ath79_eth_reset_hold;
}

/* -----------------------------------------------------------------
 * Type registration
 * ----------------------------------------------------------------- */
static const TypeInfo ath79_eth_type_info = {
    .name          = TYPE_ATH79_ETH,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ATH79EthState),
    .instance_init = ath79_eth_instance_init,
    .class_init    = ath79_eth_class_init,
};

static void ath79_eth_register_types(void)
{
    type_register_static(&ath79_eth_type_info);
}

type_init(ath79_eth_register_types);