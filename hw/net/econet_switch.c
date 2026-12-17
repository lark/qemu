/*
 * EcoNet EN7523 frame-engine MDIO window + RTL8367SC switch backend.
 *
 * See include/hw/net/econet_switch.h for the register contract.  The
 * switch register file is the shared rtl8370m model: the P-bus protocol
 * translates each 32-bit switch word into its 16-bit low/high halves and
 * stores them in the same write-after-read consistent array used by the
 * MIPS switch framework.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/net/econet_switch.h"

static uint16_t econet_phy_mmd_get(EconetPhyState *p, uint16_t dev,
                                   uint16_t addr);
static void econet_phy_mmd_set(EconetPhyState *p, uint16_t dev, uint16_t addr,
                               uint16_t value);

/* Reconstruct the 16-bit switch register address from page and word index. */
static uint32_t econet_switch_word_addr(EconetSwitchState *s, uint32_t index)
{
    return ((s->pbus_page & 0x3ff) << 6) | ((index & 0xf) << 2);
}

/*
 * The page register can address a 0x10000-byte space while the shared
 * register image only holds RTL8370M_REGS 16-bit words.  The chip-ID page
 * (0x7ffc) is answered before this is reached, so every remaining access has
 * to land inside the array: clamping keeps an out-of-range page from
 * aliasing onto an unrelated register through the image mask.
 */
static uint32_t econet_switch_reg_addr(uint32_t addr)
{
    if (addr >= RTL8370M_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "econet_switch: switch register 0x%x outside the "
                      "register image\n", addr);
        return RTL8370M_REGS - 1;
    }
    return addr;
}

static uint16_t econet_switch_reg_read(EconetSwitchState *s, uint32_t addr)
{
    return rtl8370m_get_reg(&s->chip, econet_switch_reg_addr(addr));
}

static void econet_switch_reg_write(EconetSwitchState *s, uint32_t addr,
                                    uint16_t value)
{
    rtl8370m_set_reg(&s->chip, econet_switch_reg_addr(addr), value);
}

/* Mirror one 32-bit switch register into the shared register image. */
static void econet_switch_reg_write32(EconetSwitchState *s, uint32_t addr,
                                      uint32_t value)
{
    econet_switch_reg_write(s, addr, value & 0xffff);
    econet_switch_reg_write(s, addr + 1, value >> 16);
}

static uint32_t econet_switch_reg_read32(EconetSwitchState *s, uint32_t addr)
{
    return econet_switch_reg_read(s, addr) |
           ((uint32_t)econet_switch_reg_read(s, addr + 1) << 16);
}

/*
 * Map a hardware switch port number onto a switch_core port.  The chip
 * numbers the front-panel ports from 0, so chip port n is panel port n + 1
 * (core port n + 1); the chip's CPU port is the core's CPU port.
 */
int econet_sw_to_core_port(unsigned sw)
{
    if (sw < ECONET_PANEL_PORTS) {
        return ECONET_SW_TO_PANEL(sw);
    }
    if (sw == ECONET_SW_CPU_PORT) {
        return ECONET_CORE_CPU_PORT;
    }
    return -1;
}

/*
 * Decode the MT7530-compatible port matrix in bits [23:16] of the per-port
 * control register.  In the vendor driver's numbering bits 0..5 are the
 * internal switch's front ports and bit 6 is its CPU port.  The board has
 * eight panel ports: the last two sit behind the external switch cascaded
 * off this one and are therefore outside the matrix, so they stay
 * reachable.  A zero matrix is not a valid isolation request (the driver
 * clears the field while rewriting the register), so it keeps the port
 * unrestricted.
 */
static void econet_switch_port_matrix_apply(EconetSwitchState *s, unsigned hw,
                                            uint32_t matrix)
{
    uint16_t mask = 0;
    unsigned bit;
    int port = econet_sw_to_core_port(hw);

    if (port < 0) {
        return;
    }

    s->port_matrix[hw] = matrix;
    if (!(matrix & 0x7f)) {
        switch_core_set_port_matrix(&s->core, port, 0);
        return;
    }

    for (bit = 0; bit < 6; bit++) {
        if (matrix & (1u << bit)) {
            mask |= 1u << (bit + 1);
        }
    }
    if (matrix & (1u << 6)) {
        mask |= 1u << ECONET_CORE_CPU_PORT;
    }
    /* Ports behind the external switch are always reachable. */
    mask |= (1u << 7) | (1u << 8);

    switch_core_set_port_matrix(&s->core, port, mask);
}

/*
 * Mirror the decoded per-port configuration into the shared forwarding
 * core: each front port carries the enable state, PVID and egress tag mode
 * the driver programmed, the switch CPU port stays the tagged trunk.
 */
static void econet_switch_vlan_port_apply(EconetSwitchState *s)
{
    unsigned hw;

    for (hw = 0; hw < ECONET_SW_PORT_NUM; hw++) {
        int port = econet_sw_to_core_port(hw);
        bool tagged;

        if (port < 0) {
            continue;
        }
        tagged = port == ECONET_CORE_CPU_PORT || s->port_egress_tagged[hw];
        switch_core_set_port(&s->core, port, s->port_enabled[hw], true,
                             s->vlan_pvid[hw] ? s->vlan_pvid[hw] : port + 1,
                             tagged);
        /* STP is not modelled; ports stay in the forwarding state. */
        switch_core_set_stp(&s->core, port, SWITCH_CORE_STP_FORWARDING);
    }
}

/*
 * Mirror one decoded VLAN table entry into the forwarding core.  The entry
 * carries the member set; a VID without a valid entry floods, which is what
 * the hardware does with an empty VLAN table.
 */
static void econet_switch_vlan_entry_apply(EconetSwitchState *s, unsigned vid)
{
    uint32_t attr = s->vlan_wadv1[vid];
    uint32_t codes = s->vlan_port_code[vid];
    uint16_t member = 0;
    uint16_t tagged = 0;
    unsigned hw;

    if (attr & ECONET_SW_VAWD1_VALID) {
        for (hw = 0; hw < ECONET_SW_PORT_NUM; hw++) {
            unsigned code = (codes >> (2 * hw)) & 3;
            int port = econet_sw_to_core_port(hw);

            if (!code || port < 0) {
                continue;
            }
            member |= 1u << port;
            if (code == 2) {
                tagged |= 1u << port;
            }
        }
    }
    switch_core_set_vlan(&s->core, vid, member, tagged);
}

/*
 * Rebuild the default port-based VLAN plan from the per-port PVIDs: every
 * port whose PVID is `vid` is an untagged member of that VID and the CPU
 * port is a tagged member of each VLAN in use, so a bridge can carry the
 * per-port tags on the CPU link.
 */
static void econet_switch_vlan_defaults_apply(EconetSwitchState *s)
{
    unsigned hw;

    for (hw = 0; hw < ECONET_PANEL_PORTS; hw++) {
        int port = econet_sw_to_core_port(hw);
        uint16_t vid = s->vlan_pvid[hw];
        uint16_t member = 0;
        uint16_t tagged = 0;

        if (port < 0 || !vid) {
            continue;
        }
        member = s->core.vlan_member[vid] | (1u << port) |
                 (1u << ECONET_CORE_CPU_PORT);
        tagged = s->core.vlan_tagged[vid] | (1u << ECONET_CORE_CPU_PORT);
        switch_core_set_vlan(&s->core, vid, member, tagged);
    }
}

/*
 * Recompute the whole forwarding VLAN table: the entries the driver wrote
 * through the VTCR window win over the port-based defaults, which are laid
 * down last (and merged into what is already there).
 */
static void econet_switch_vlan_rebuild(EconetSwitchState *s)
{
    unsigned vid;

    switch_core_flush_vlans(&s->core);

    for (vid = 0; vid < ECONET_SW_VLAN_NUM; vid++) {
        if (s->vlan_wadv1[vid] & ECONET_SW_VAWD1_VALID) {
            econet_switch_vlan_entry_apply(s, vid);
        }
    }

    econet_switch_vlan_defaults_apply(s);
}

/*
 * Load the staged VLAN table entry of `vid` into VAWD1/VAWD2 of the shared
 * register image, so that the reads that follow the VTCR command see it in
 * both windows.
 */
static void econet_switch_vlan_stage_load(EconetSwitchState *s, uint32_t vid)
{
    s->vlan_stage1 = s->vlan_wadv1[vid];
    s->vlan_stage2 = s->vlan_port_code[vid];
    econet_switch_reg_write32(s, ECONET_SW_VAWD1, s->vlan_stage1);
    econet_switch_reg_write32(s, ECONET_SW_VAWD2, s->vlan_stage2);
}

/*
 * Decode one write to the SoC switch register block.  `addr` is a p-bus
 * address, i.e. the frame-engine offsets shifted down by 0x8000, which is
 * also where the driver lands when it reaches the switch through the p-bus
 * window instead of the frame engine.  The value is mirrored into the shared
 * register image first, so both windows read back the same state.
 */
static void econet_switch_sw_write(EconetSwitchState *s, uint32_t addr,
                                   uint32_t value)
{
    uint32_t vid;
    unsigned hw;

    econet_switch_reg_write32(s, addr, value);

    if (addr >= ECONET_SW_PORT_BASE(0) &&
        addr < ECONET_SW_PORT_BASE(ECONET_SW_PORT_NUM)) {
        hw = (addr - ECONET_SW_PORT_BASE(0)) / 0x100;

        if (addr == ECONET_SW_PORT_MODE(hw)) {
            /* Bits [23:16] carry the port matrix of this ingress port. */
            econet_switch_port_matrix_apply(s, hw, (value >> 16) & 0xff);
            /*
             * Port mode: bits [1:0] carry the mode, and a programmed mode
             * enables the port MAC.  A zero field is not taken as "disable":
             * the port-matrix update clears those bits while it rewrites the
             * bridge index, and that must not take a working port down.
             */
            if (value & ECONET_SW_PORT_MODE_MASK) {
                s->port_enabled[hw] = true;
                econet_switch_vlan_port_apply(s);
            }
            return;
        }
        if (addr == ECONET_SW_PORT_ATTR(hw)) {
            /* PVC egress tag mode: 1 keeps/inserts the 802.1Q tag. */
            s->port_egress_tagged[hw] =
                ((value >> ECONET_SW_PORT_PVC_ETAG_SHIFT) &
                 ECONET_SW_PORT_PVC_ETAG_MASK) ==
                ECONET_SW_PORT_PVC_ETAG_TAGGED;
            econet_switch_vlan_port_apply(s);
            return;
        }
        if (addr == ECONET_SW_PORT_PVID(hw)) {
            s->vlan_pvid[hw] = value & (ECONET_SW_VLAN_NUM - 1);
            econet_switch_vlan_port_apply(s);
            econet_switch_vlan_rebuild(s);
        }
        return;
    }

    if (addr == ECONET_SW_VAWD1) {
        s->vlan_stage1 = value;
        return;
    }
    if (addr == ECONET_SW_VAWD2) {
        s->vlan_stage2 = value;
        return;
    }
    if (addr != ECONET_SW_VTCR || !(value & ECONET_SW_VTCR_BUSY)) {
        return;
    }

    vid = value & (ECONET_SW_VLAN_NUM - 1);
    if (value & ECONET_SW_VTCR_WRITE) {
        /* Commit the staged VAWD1/VAWD2 words as the entry of this VID. */
        s->vlan_wadv1[vid] = s->vlan_stage1;
        s->vlan_port_code[vid] = s->vlan_stage2;
        econet_switch_vlan_entry_apply(s, vid);
    } else {
        /* Load the entry for the driver's read-modify-write sequence. */
        econet_switch_vlan_stage_load(s, vid);
    }
}

/*
 * Per-port MIB counter value.  The model keeps real byte and packet
 * counters in the forwarding core; counting is only enabled once the driver
 * sets the MIB enable bit, as on the hardware.
 */
static uint32_t econet_switch_mib_counter(EconetSwitchState *s, unsigned hw,
                                          unsigned ofs)
{
    uint32_t ctrl = s->regs[ECONET_SW_MIB_CTRL / sizeof(uint32_t)];
    int port = econet_sw_to_core_port(hw);
    const SwitchCorePort *p;

    if (!(ctrl & ECONET_SW_MIB_EN) || port < 0) {
        return 0;
    }
    p = &s->core.ports[port];
    switch (ofs) {
    case ECONET_SW_MIB_PKT:
        return (uint32_t)(p->rx_packets + p->tx_packets);
    case ECONET_SW_MIB_BYTES:
        return (uint32_t)(p->rx_bytes + p->tx_bytes);
    default:
        /* Other words in the group are not counters the model tracks. */
        return 0;
    }
}

/*
 * Decode a write of the MIB control register.  Bits [16+port] are
 * write-1-to-clear commands: a rising edge drops that port's counter.
 */
static void econet_switch_mib_ctrl_update(EconetSwitchState *s,
                                          uint32_t old_value, uint32_t value)
{
    uint32_t clears = value & ~old_value;
    unsigned hw;

    for (hw = 0; hw < ECONET_SW_MIB_PORTS; hw++) {
        int port;

        if (!(clears & (1u << (16 + hw)))) {
            continue;
        }
        port = econet_sw_to_core_port(hw);
        if (port >= 0) {
            s->core.ports[port].rx_bytes = 0;
            s->core.ports[port].tx_bytes = 0;
        }
    }
}

static bool econet_switch_mib_addr(uint32_t addr, unsigned *hw, unsigned *ofs)
{
    uint32_t off;

    if (addr < ECONET_SW_MIB_GROUP(0) ||
        addr >= ECONET_SW_MIB_GROUP(ECONET_SW_MIB_PORTS)) {
        return false;
    }
    off = addr - ECONET_SW_MIB_GROUP(0);
    if (off & 3) {
        return false;
    }
    *hw = off / 0x100;
    *ofs = off & 0xff;
    return true;
}

static uint16_t econet_switch_word_read(EconetSwitchState *s, uint32_t index,
                                        bool high)
{
    uint32_t addr = econet_switch_word_addr(s, index);
    unsigned hw;
    unsigned ofs;
    uint32_t counter;

    /*
     * Chip-ID register at p-bus address 0x7ffc.  detect_switch() probes it
     * and compares the high half against 0x7530 to recognise the
     * MT7530-compatible switch core; only then does the driver enable the
     * special-tag RX path that maps frames to eth0.1..eth0.4.
     */
    if (addr == 0x7ffc) {
        return high ? 0x7530 : 0x0000;
    }

    /*
     * MAC-filter control.  Bit 15 is the command-busy flag: the driver
     * writes the flush command with the bit set and polls until the
     * hardware has completed it, so report it as always finished.
     */
    if (addr == ECONET_SW_PBUS_ADDR(ECONET_FE_MAC_TBL_CTRL)) {
        return econet_switch_reg_read(s, addr) & ~ECONET_FE_MAC_TBL_BUSY;
    }

    /*
     * VLAN table command register: the driver polls bit 31 until the
     * hardware has finished the read/write command.
     */
    if (addr == ECONET_SW_VTCR && high) {
        return econet_switch_reg_read(s, addr + 1) &
               ~(ECONET_SW_VTCR_BUSY >> 16);
    }

    /* MIB control and the per-port counter are outside the register image. */
    if (addr == ECONET_SW_MIB_CTRL) {
        uint32_t ctrl = s->regs[ECONET_SW_MIB_CTRL / sizeof(uint32_t)];

        return high ? ctrl >> 16 : ctrl & 0xffff;
    }
    if (econet_switch_mib_addr(addr, &hw, &ofs)) {
        counter = econet_switch_mib_counter(s, hw, ofs);
        return high ? counter >> 16 : counter & 0xffff;
    }

    return econet_switch_reg_read(s, addr + (high ? 1 : 0));
}

static void econet_switch_word_write(EconetSwitchState *s, uint32_t index,
                                     bool high, uint16_t value)
{
    uint32_t addr = econet_switch_word_addr(s, index);
    unsigned hw;
    unsigned ofs;

    /* MIB control is a frame-engine register, not part of the chip image. */
    if (addr == ECONET_SW_MIB_CTRL) {
        uint32_t *ctrl = &s->regs[ECONET_SW_MIB_CTRL / sizeof(uint32_t)];
        uint32_t old = *ctrl;
        uint32_t value32;

        if (high) {
            value32 = (old & 0xffff) | ((uint32_t)value << 16);
        } else {
            value32 = (old & 0xffff0000) | value;
        }
        econet_switch_mib_ctrl_update(s, old, value32);
        *ctrl = value32;
        return;
    }
    /* MIB counters are read-only. */
    if (econet_switch_mib_addr(addr, &hw, &ofs)) {
        return;
    }

    econet_switch_reg_write(s, addr + (high ? 1 : 0), value);

    /*
     * A 32-bit switch register is only complete once the high half has been
     * written, so decode the p-bus accesses there.
     */
    if (high) {
        econet_switch_sw_write(s, addr,
                               econet_switch_reg_read(s, addr) |
                               ((uint32_t)value << 16));
    }
}

static uint16_t econet_switch_mdio_read(EconetSwitchState *s, uint32_t reg)
{
    /*
     * Internal PHY MMD window (eth_ephy.ko tcMiiExtStation{Read,Write}_CL22):
     *   1f <- 0, 0d <- device, 0e <- address, 0d <- 0x4000 | device,
     *   0e -> data.  Registers 13/14 double as P-bus word indices, so the
     *   window is only taken when that exact sequence was seen.
     */
    if (reg == ECONET_PHY_REG_MMD_DATA && s->intr_mmd_state == 4) {
        uint16_t value = econet_phy_mmd_get(&s->phy[0], s->intr_mmd_dev,
                                            s->intr_mmd_addr);

        s->intr_mmd_state = 0;
        return value;
    }
    s->intr_mmd_state = 0;

    if (reg == ECONET_SWITCH_REG_PAGE) {
        return s->pbus_page;
    }
    if (reg == ECONET_SWITCH_REG_HIGH) {
        return econet_switch_word_read(s, s->pbus_latch, true);
    }
    if (reg < ECONET_SWITCH_REG_HIGH) {
        s->pbus_latch = reg;
        return econet_switch_word_read(s, reg, false);
    }

    return 0;
}

static void econet_switch_mdio_write(EconetSwitchState *s, uint32_t reg,
                                     uint16_t value)
{
    /*
     * Track the internal PHY MMD window sequence described in
     * econet_switch_mdio_read(); any other access cancels it.
     */
    if (reg == ECONET_PHY_REG_PAGE) {
        s->intr_mmd_state = value == 0 ? 1 : 0;
        s->pbus_page = value;
        return;
    }

    switch (s->intr_mmd_state) {
    case 1:
        if (reg == ECONET_PHY_REG_MMD_ADDR && value <= 0x1f) {
            s->intr_mmd_dev = value;
            s->intr_mmd_state = 2;
            return;
        }
        break;
    case 2:
        if (reg == ECONET_PHY_REG_MMD_DATA) {
            s->intr_mmd_addr = value;
            s->intr_mmd_state = 3;
            return;
        }
        break;
    case 3:
        if (reg == ECONET_PHY_REG_MMD_ADDR) {
            s->intr_mmd_dev = value & 0x3fff;
            s->intr_mmd_state = 4;
            return;
        }
        break;
    case 4:
        if (reg == ECONET_PHY_REG_MMD_DATA) {
            econet_phy_mmd_set(&s->phy[0], s->intr_mmd_dev,
                               s->intr_mmd_addr, value);
            s->intr_mmd_state = 0;
            return;
        }
        break;
    default:
        break;
    }
    s->intr_mmd_state = 0;

    if (reg == ECONET_SWITCH_REG_HIGH) {
        econet_switch_word_write(s, s->pbus_latch, true, value);
        return;
    }
    if (reg < ECONET_SWITCH_REG_HIGH) {
        s->pbus_latch = reg;
        econet_switch_word_write(s, reg, false, value);
    }
}

/*
 * External PHY model.
 *
 * The board has two PHY groups behind the eight front-panel ports: the four
 * 1G ports (panel 1..4) use the SoC's GE PHYs, addressed on MDIO 9..12, and
 * the four 2.5G ports (panel 5..8) use RTL8221B PHYs on MDIO addresses 1..4.
 * Every other slot reads back as 0xffff so that PHY scanning terminates the
 * way it does on hardware.
 */
static bool econet_phy_present(uint32_t phy)
{
    return (phy >= 1 && phy <= 4) || (phy >= 9 && phy <= 12);
}

static uint32_t econet_phy_mmd_tag(uint16_t dev, uint16_t addr)
{
    return ((uint32_t)dev << 16) | addr;
}

static uint16_t econet_phy_mmd_get(EconetPhyState *p, uint16_t dev,
                                   uint16_t addr)
{
    uint32_t tag = econet_phy_mmd_tag(dev, addr);
    int i;

    /* 0xb800 bit 6 reports the completion of a 0xb820 command and clears
     * on read; rtl8226b_phy_init() polls it set and then clear. */
    if (dev == 0x1f && addr == 0xb800 && p->b800_arm) {
        p->b800_arm = false;
        return 0x0040;
    }

    /*
     * 0x17a bit 8 is the analog comparator output of the SerDes/Rext
     * calibration.  The vendor loops trim a code until this bit flips, so
     * alternate it per read: each search step then converges after one
     * iteration instead of walking to a saturated table index.
     */
    if (dev == 0x1e && addr == 0x17a) {
        uint16_t value = p->cmp_bit ? 0x0100 : 0x0000;

        p->cmp_bit = !p->cmp_bit;
        return value;
    }

    for (i = 0; i < ECONET_PHY_MMD_ENTRIES; i++) {
        if (p->mmd[i].tag == tag) {
            return p->mmd[i].value;
        }
    }
    /*
     * Unwritten MMD registers read as "operation complete" (bit 0).  The
     * SerDes/Rext calibration routines poll status registers in device 0x1e
     * and treat bit 0 as the done flag; returning all-zero makes every step
     * fail after its full timeout.
     */
    return 0x0001;
}

static void econet_phy_mmd_set(EconetPhyState *p, uint16_t dev, uint16_t addr,
                               uint16_t value)
{
    uint32_t tag = econet_phy_mmd_tag(dev, addr);
    int i;

    if (dev == 0x1f && addr == 0xb820) {
        p->b800_arm = true;
    }

    for (i = 0; i < ECONET_PHY_MMD_ENTRIES; i++) {
        if (p->mmd[i].tag == tag) {
            p->mmd[i].value = value;
            return;
        }
    }

    /* Replace the oldest entry in round-robin order. */
    p->mmd[p->mmd_next].tag = tag;
    p->mmd[p->mmd_next].value = value;
    p->mmd_next = (p->mmd_next + 1) % ECONET_PHY_MMD_ENTRIES;
}

static uint16_t econet_phy_read(EconetSwitchState *s, uint32_t phy,
                                uint32_t reg)
{
    EconetPhyState *p = &s->phy[phy];

    if (!econet_phy_present(phy)) {
        return 0xffff;
    }

    switch (reg) {
    case ECONET_PHY_REG_MMD_ADDR:
        return p->mmd_dev;
    case ECONET_PHY_REG_MMD_DATA:
        if (p->mmd_armed) {
            return econet_phy_mmd_get(p, p->mmd_dev, p->mmd_addr);
        }
        return p->regs[ECONET_PHY_REG_MMD_DATA];
    case ECONET_PHY_REG_PAGE:
        return p->page;
    default:
        return p->regs[reg & (ECONET_PHY_REG_COUNT - 1)];
    }
}

static void econet_phy_write(EconetSwitchState *s, uint32_t phy, uint32_t reg,
                             uint16_t value)
{
    EconetPhyState *p = &s->phy[phy];

    if (!econet_phy_present(phy)) {
        return;
    }

    switch (reg) {
    case ECONET_PHY_REG_MMD_ADDR:
        if (value & ECONET_PHY_MMD_EXEC) {
            /* Execute: register 14 holds the MMD address. */
            p->mmd_addr = p->regs[ECONET_PHY_REG_MMD_DATA];
            p->mmd_armed = true;
        } else {
            p->mmd_dev = value & 0x1f;
            p->mmd_armed = false;
        }
        p->regs[ECONET_PHY_REG_MMD_ADDR] = value;
        break;
    case ECONET_PHY_REG_MMD_DATA:
        if (p->mmd_armed) {
            /* First access after the execute write is the payload; the
             * transaction ends here, so the window has to be closed. */
            econet_phy_mmd_set(p, p->mmd_dev, p->mmd_addr, value);
            p->mmd_armed = false;
        }
        p->regs[ECONET_PHY_REG_MMD_DATA] = value;
        break;
    case ECONET_PHY_REG_PAGE:
        p->page = value;
        p->regs[ECONET_PHY_REG_PAGE] = value;
        break;
    default:
        p->regs[reg & (ECONET_PHY_REG_COUNT - 1)] = value;
        break;
    }
}

static void econet_phy_reset(EconetPhyState *p)
{
    int i;

    memset(p, 0, sizeof(*p));
    for (i = 0; i < ECONET_PHY_MMD_ENTRIES; i++) {
        p->mmd[i].tag = UINT32_MAX;
    }

    /* Identity of an RTL8226-class PHY; the driver's version table matches
     * register 3 and derives the link/MDIO quirks from it. */
    p->regs[0] = 0x1140;    /* BMCR: auto-negotiation enabled */
    p->regs[1] = 0x796d;    /* BMSR: 1000X/100X/10X capable, link up */
    p->regs[2] = 0x001c;    /* PHYID1: Realtek */
    p->regs[3] = 0x9421;    /* PHYID2: recognised 2.5G PHY version */

    /*
     * Status bits the 8226B driver polls through the 0x1f device.  Without
     * them rtl8226b_phy_init() spins for 99 seconds per PHY (1000 x 99
     * delay loops) and the port never comes up.
     */
    econet_phy_mmd_set(p, 0x1f, 0xa420, 0x0003);   /* ready */
    econet_phy_mmd_set(p, 0x1f, 0xa434, 0x0004);   /* SerDes option done */
}

/*
 * Switch register file MDIO address.  eth.ko's gswPbusRead()/gswPbusWrite()
 * always target phy 31, while the internal-PHY MMD window used by eth_ephy
 * is addressed through phy 0; both share the indirect p-bus register
 * protocol implemented below.
 */
#define ECONET_SWITCH_MDIO_PHY 0x1f

static bool econet_mdio_is_switch_phy(uint32_t phy)
{
    return phy == 0 || phy == ECONET_SWITCH_MDIO_PHY;
}

static void econet_switch_mdio_run(EconetSwitchState *s, uint32_t cmd)
{
    uint32_t phy = (cmd >> ECONET_MDIO_PHY_SHIFT) & 0x1f;
    uint32_t reg = (cmd >> ECONET_MDIO_REG_SHIFT) & 0x1f;
    uint32_t op = (cmd & ECONET_MDIO_OPCODE_MASK) >> ECONET_MDIO_OPCODE_SHIFT;
    uint16_t data = cmd & ECONET_MDIO_DATA_MASK;

    switch (op) {
    case ECONET_MDIO_OP_READ:
        if (econet_mdio_is_switch_phy(phy)) {
            data = econet_switch_mdio_read(s, reg);
        } else {
            data = econet_phy_read(s, phy, reg);
        }
        break;
    case ECONET_MDIO_OP_WRITE:
        if (econet_mdio_is_switch_phy(phy)) {
            econet_switch_mdio_write(s, reg, data);
        } else {
            econet_phy_write(s, phy, reg, data);
        }
        data = 0;
        break;
    case ECONET_MDIO_OP_C45_ADDR:
        /* The register field carries the MMD device; the address is in the
         * data field and is needed by the following data phase. */
        s->c45_dev = (cmd >> ECONET_MDIO_REG_SHIFT) & 0x1f;
        s->c45_phy = phy;
        s->c45_addr = data;
        s->c45_valid = true;
        data = 0;
        break;
    case ECONET_MDIO_OP_C45_WRITE:
        if (!s->c45_valid) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: C45 write on phy %" PRIu32 " without an "
                          "address phase\n", __func__, phy);
        } else if (phy != s->c45_phy) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: C45 write on phy %" PRIu32 " but the address "
                          "phase latched phy %" PRIu32 "\n",
                          __func__, phy, s->c45_phy);
        } else if (econet_phy_present(phy)) {
            econet_phy_mmd_set(&s->phy[phy], s->c45_dev, s->c45_addr, data);
        }
        s->c45_valid = false;
        data = 0;
        break;
    case ECONET_MDIO_OP_C45_READ:
        if (!s->c45_valid) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: C45 read on phy %" PRIu32 " without an "
                          "address phase\n", __func__, phy);
            data = 0xffff;
        } else if (phy != s->c45_phy) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: C45 read on phy %" PRIu32 " but the address "
                          "phase latched phy %" PRIu32 "\n",
                          __func__, phy, s->c45_phy);
            data = 0xffff;
        } else if (econet_phy_present(phy)) {
            data = econet_phy_mmd_get(&s->phy[phy], s->c45_dev, s->c45_addr);
        } else {
            data = 0xffff;
        }
        s->c45_valid = false;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: unsupported MDIO opcode 0x%x\n",
                      __func__, op);
        data = 0;
        break;
    }

    /* The command register returns to idle with the result in the low half. */
    s->regs[ECONET_FE_MDIO_CTRL / sizeof(uint32_t)] = data;
}

static uint64_t econet_switch_read(void *opaque, hwaddr offset, unsigned size)
{
    EconetSwitchState *s = ECONET_SWITCH(opaque);

    if (offset >= ECONET_SWITCH_MMIO_SIZE || (offset & 3)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    if (offset == ECONET_FE_MDIO_STATUS) {
        /*
         * MDIO status.  Bit 31 is the busy flag of a transaction in flight,
         * bits [31:16] carry the embedded-switch signature.  detect_switch()
         * compares bits [31:16] against 0x7530 and drives the SoC switch
         * register block when they match.
         */
        return (uint64_t)0x7530 << 16;
    }

    /*
     * Flow-counter mode registers: bit 30 is the update completion flag
     * qdma_api polls.  One of them (0x8804) aliases the switch window, so it
     * has to be decoded before the switch block below.
     */
    if (offset == ECONET_FE_FLOWCNT_CFG_LAN ||
        offset == ECONET_FE_FLOWCNT_CFG_MID ||
        offset == ECONET_FE_FLOWCNT_CFG_WAN ||
        offset == ECONET_FE_FLOWCNT_CFG_HI) {
        return s->regs[offset / sizeof(uint32_t)] | ECONET_FE_TRTCM_DONE;
    }

    /*
     * DSCP update control words sit at the LAN/WAN/QDMA instance bases.
     * Match them exactly: the low 13 bits are shared with switch registers.
     */
    if (offset == ECONET_FE_DSCP_CTRL ||
        offset == ECONET_FE_QDMA_OFFSET + ECONET_FE_DSCP_CTRL ||
        offset == ECONET_FE_WAN_OFFSET + ECONET_FE_DSCP_CTRL) {
        return s->regs[offset / sizeof(uint32_t)] & ~ECONET_MDIO_BUSY;
    }

    /*
     * The SoC switch register block sits in the 0x8000..0xbfff part of the
     * window and is served from the shared register image, so the
     * frame-engine and the p-bus paths always read the same state.
     */
    if (ECONET_SW_FE_WINDOW(offset)) {
        uint32_t addr = ECONET_SW_PBUS_ADDR(offset);
        uint32_t value = econet_switch_reg_read32(s, addr);

        if (addr == ECONET_SW_PBUS_ADDR(ECONET_FE_MAC_TBL_CTRL)) {
            /*
             * SoC MAC-table control: bit 15 is the busy flag that the
             * hardware clears once the flush command has been executed.
             */
            value &= ~ECONET_FE_MAC_TBL_BUSY;
        } else if (addr == ECONET_SW_VTCR) {
            /*
             * VLAN table command register, reached directly in the
             * frame-engine window.  The driver polls bit 31 until the
             * command has finished.
             */
            value &= ~ECONET_SW_VTCR_BUSY;
        }
        return value;
    }

    if (offset == ECONET_FE_PPE_SRAM_CTRL ||
        offset == ECONET_FE_IFC_CMD ||
        offset == ECONET_FE_MC_VLAN_CMD) {
        /*
         * Command registers whose completion is signalled by bit 31.
         * hw_nat.ko, ifc.ko and fe_core.ko poll it a few times and treat
         * a negative value as success.
         */
        return s->regs[offset / sizeof(uint32_t)] | ECONET_MDIO_BUSY;
    }

    switch (offset & 0x1fff) {
    case ECONET_FE_TRTCM_CFG0:
    case ECONET_FE_TRTCM_CFG1:
    case ECONET_FE_TRTCM_CFG2:
    case ECONET_FE_TRTCM_CFG3:
        /*
         * Traffic-shaping config registers: bit 30 reads as the update
         * completion flag that qdma_api polls after programming a queue.
         */
        return s->regs[offset / sizeof(uint32_t)] | ECONET_FE_TRTCM_DONE;
    default:
        break;
    }

    /* QDMA ring/status registers live in their own window. */
    if (econet_fe_is_qdma_offset(offset)) {
        return econet_fe_read(s, offset);
    }

    /*
     * Per-port MAC status (PMSR) in the switch window: bit 0 is link, which
     * the driver polls.  It is derived from the forwarding core, so it is
     * never whatever the driver last happened to write.
     */
    if (ECONET_SW_FE_WINDOW(offset)) {
        uint32_t pbus = ECONET_SW_PBUS_ADDR(offset);

        if (pbus >= ECONET_SW_PMSR_BASE(0) &&
            pbus < ECONET_SW_PMSR_BASE(ECONET_SW_PORT_NUM) &&
            !((pbus - ECONET_SW_PMSR_BASE(0)) & 0xff)) {
            unsigned hw = (pbus - ECONET_SW_PMSR_BASE(0)) / 0x100;
            int port = econet_sw_to_core_port(hw);

            return (port >= 0 && s->core.ports[port].link_up)
                   ? ECONET_SW_PMSR_LINK : 0;
        }
    }

    return s->regs[offset / sizeof(uint32_t)];
}

static void econet_switch_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    EconetSwitchState *s = ECONET_SWITCH(opaque);

    if (offset >= ECONET_SWITCH_MMIO_SIZE || (offset & 3)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    if (offset == ECONET_FE_MDIO_CTRL && (value & ECONET_MDIO_BUSY)) {
        econet_switch_mdio_run(s, value);
        return;
    }

    if (econet_fe_is_qdma_offset(offset)) {
        econet_fe_write(s, offset, value);
        return;
    }

    /*
     * The flow-counter mode registers are frame-engine registers even though
     * one of them (0x8804) aliases the switch window, so keep them out of the
     * switch register image.
     */
    if (offset == ECONET_FE_FLOWCNT_CFG_LAN ||
        offset == ECONET_FE_FLOWCNT_CFG_MID ||
        offset == ECONET_FE_FLOWCNT_CFG_WAN ||
        offset == ECONET_FE_FLOWCNT_CFG_HI) {
        s->regs[offset / sizeof(uint32_t)] = value;
        return;
    }

    /*
     * The 0x8000..0xbfff part of the window is the SoC switch register block
     * when the internal switch is used; decode it so that the forwarding core
     * follows what the firmware programmed.
     */
    if (ECONET_SW_FE_WINDOW(offset)) {
        econet_switch_sw_write(s, ECONET_SW_PBUS_ADDR(offset), value);
        return;
    }

    if (offset == ECONET_SW_MIB_CTRL) {
        econet_switch_mib_ctrl_update(s,
                                      s->regs[offset / sizeof(uint32_t)],
                                      value);
    }
    s->regs[offset / sizeof(uint32_t)] = value;

    /* PPE staging-window command: load or store a flow-table entry. */
    if (offset == ECONET_FE_PPE_CMD) {
        econet_fe_ppe_cmd(s, value);
    }
}

static const MemoryRegionOps econet_switch_ops = {
    .read = econet_switch_read,
    .write = econet_switch_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void econet_switch_reset(DeviceState *dev)
{
    EconetSwitchState *s = ECONET_SWITCH(dev);
    unsigned i;
    unsigned hw;

    memset(s->regs, 0, sizeof(s->regs));
    rtl8370m_reset(&s->chip);
    s->pbus_page = 0;
    s->pbus_latch = 0;
    s->c45_dev = 0;
    s->c45_phy = 0;
    s->c45_addr = 0;
    s->c45_valid = false;
    s->intr_mmd_state = 0;
    s->intr_mmd_dev = 0;
    s->intr_mmd_addr = 0;

    /* Drop whatever VLAN table and per-port PVIDs the driver programmed. */
    memset(s->vlan_wadv1, 0, sizeof(s->vlan_wadv1));
    memset(s->vlan_port_code, 0, sizeof(s->vlan_port_code));
    memset(s->vlan_pvid, 0, sizeof(s->vlan_pvid));
    s->vlan_stage1 = 0;
    s->vlan_stage2 = 0;

    /* Ports start enabled and untagged, the CPU port stays the trunk. */
    for (hw = 0; hw < ECONET_SW_PORT_NUM; hw++) {
        s->port_enabled[hw] = true;
        s->port_egress_tagged[hw] = hw == ECONET_SW_CPU_PORT;
        s->port_matrix[hw] = 0;
        switch_core_set_port_matrix(&s->core, econet_sw_to_core_port(hw), 0);
    }

    /* The flow table lives in PPE SRAM; a reset clears it too. */
    memset(s->ppe_foe, 0, sizeof(s->ppe_foe));
    memset(s->ppe_bound, 0, sizeof(s->ppe_bound));
    s->ppe_dram_index_num = 0;
    s->ppe_dram_refresh_ns = 0;
    s->ppe_hits = 0;

    for (i = 0; i < ECONET_SWITCH_PHY_NUM; i++) {
        econet_phy_reset(&s->phy[i]);
    }

    /*
     * Default VLAN plan used by the vendor firmware: panel port p is the
     * untagged member of VID p, and the CPU port is a tagged member of every
     * port VLAN (br-lan carries the per-port VLAN tags on eth0).  The plan is
     * derived from the per-port PVIDs so that it follows the driver when it
     * reprograms them.
     */
    for (hw = 0; hw < ECONET_PANEL_PORTS; hw++) {
        s->vlan_pvid[hw] = ECONET_SW_TO_PANEL(hw);
    }
    econet_switch_vlan_port_apply(s);
    econet_switch_vlan_rebuild(s);
    s->core.enabled = true;

    econet_fe_reset(s);
}

/*
 * The frame engine reports frames received from a switch port through
 * core.cpu_rx; it is wired to the GMAC RX ring by the data path model.
 */
static void econet_switch_cpu_rx(void *opaque, const uint8_t *buf, size_t len,
                                 uint8_t src_port)
{
    EconetSwitchState *s = opaque;

    /*
     * The PPE sits in front of the CPU port: a frame matching a bound flow
     * entry is rewritten and forwarded by the engine, so the stack never
     * sees it.
     */
    if (econet_fe_ppe_offload(s, buf, len)) {
        return;
    }
    econet_fe_receive(s, src_port, buf, len);
}

void econet_switch_cpu_transmit(EconetSwitchState *s, const uint8_t *buf,
                                size_t len)
{
    switch_core_forward(&s->core, ECONET_CORE_CPU_PORT, buf, len);
}

static void econet_switch_realize(DeviceState *dev, Error **errp)
{
    EconetSwitchState *s = ECONET_SWITCH(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    int i;

    memory_region_init_io(&s->mmio, OBJECT(dev), &econet_switch_ops, s,
                          TYPE_ECONET_SWITCH, ECONET_SWITCH_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);

    /* LAN QDMA interrupt groups (GIC SPI 37/55/56/57, wired by the board). */
    for (i = 0; i < 4; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }

    s->core.num_ports = ECONET_CORE_NUM_PORTS;
    s->core.cpu_port_id = ECONET_CORE_CPU_PORT;

    /* External port NICs: the board bound -netdev backends to nic_conf
     * before realize, so create them now. */
    switch_core_create_port_nics(&s->core, object_get_typename(OBJECT(s)),
                                 "econet-switch.port%d",
                                 &dev->mem_reentrancy_guard);
    s->core.cpu_rx = econet_switch_cpu_rx;
    s->core.cpu_rx_opaque = s;
}

/* The port array must exist before the board binds -netdev backends. */
static void econet_switch_instance_init(Object *obj)
{
    EconetSwitchState *s = ECONET_SWITCH(obj);

    switch_core_init(&s->core, ECONET_CORE_NUM_PORTS,
                     ECONET_CORE_CPU_PORT, false);
}

/*
 * Migration state.  The device is fully rebuildable from its registers and
 * decoded tables: the switch register image, the VLAN/port plan, the PHY
 * files, the QDMA rings and the PPE flow table are all plain data.  The
 * shared forwarding core is migrated through its value fields only; its NIC
 * pointers and the CPU receive callback are host objects that are wired up
 * again by realize() on the destination.
 */
static const VMStateDescription vmstate_econet_phy_mmd = {
    .name = "econet-phy-mmd",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(tag, EconetPhyMmd),
        VMSTATE_UINT16(value, EconetPhyMmd),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_econet_phy = {
    .name = "econet-phy",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, EconetPhyState, ECONET_PHY_REG_COUNT),
        VMSTATE_UINT16(page, EconetPhyState),
        VMSTATE_UINT16(mmd_dev, EconetPhyState),
        VMSTATE_UINT16(mmd_addr, EconetPhyState),
        VMSTATE_BOOL(mmd_armed, EconetPhyState),
        VMSTATE_STRUCT_ARRAY(mmd, EconetPhyState, ECONET_PHY_MMD_ENTRIES, 1,
                             vmstate_econet_phy_mmd, EconetPhyMmd),
        VMSTATE_UINT32(mmd_next, EconetPhyState),
        VMSTATE_BOOL(b800_arm, EconetPhyState),
        VMSTATE_BOOL(cmp_bit, EconetPhyState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_econet_qdma_ring = {
    .name = "econet-qdma-ring",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(base, EconetQdmaRing),
        VMSTATE_UINT32(cursor, EconetQdmaRing),
        VMSTATE_UINT32(didx, EconetQdmaRing),
        VMSTATE_UINT32(count, EconetQdmaRing),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_econet_qdma = {
    .name = "econet-qdma",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(tx, EconetQdmaState, ECONET_QDMA_TX_RINGS, 1,
                             vmstate_econet_qdma_ring, EconetQdmaRing),
        VMSTATE_STRUCT_ARRAY(rx, EconetQdmaState, ECONET_QDMA_RX_RINGS, 1,
                             vmstate_econet_qdma_ring, EconetQdmaRing),
        VMSTATE_UINT32(status_tx, EconetQdmaState),
        VMSTATE_UINT32(status_rx, EconetQdmaState),
        VMSTATE_UINT32(used_pool, EconetQdmaState),
        VMSTATE_UINT32(used_len, EconetQdmaState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_switch_core_port = {
    .name = "switch-core-port",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(port_id, SwitchCorePort),
        VMSTATE_BOOL(enabled, SwitchCorePort),
        VMSTATE_BOOL(link_up, SwitchCorePort),
        VMSTATE_UINT8(speed, SwitchCorePort),
        VMSTATE_BOOL(autoneg, SwitchCorePort),
        VMSTATE_UINT16(pvid, SwitchCorePort),
        VMSTATE_BOOL(tagged, SwitchCorePort),
        VMSTATE_UINT8(stp_state, SwitchCorePort),
        VMSTATE_UINT16(fwd_mask, SwitchCorePort),
        VMSTATE_UINT64(tx_bytes, SwitchCorePort),
        VMSTATE_UINT64(rx_bytes, SwitchCorePort),
        VMSTATE_UINT64(tx_packets, SwitchCorePort),
        VMSTATE_UINT64(rx_packets, SwitchCorePort),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_switch_core = {
    .name = "switch-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(num_ports, SwitchCore),
        VMSTATE_UINT8(cpu_port_id, SwitchCore),
        VMSTATE_BOOL(enabled, SwitchCore),
        VMSTATE_UINT16_ARRAY(vlan_member, SwitchCore, 4096),
        VMSTATE_UINT16_ARRAY(vlan_tagged, SwitchCore, 4096),
        VMSTATE_BOOL(vlan_tag_in_vtu, SwitchCore),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_rtl8370m = {
    .name = "econet-switch-chip",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, RTL8370MState, RTL8370M_REGS),
        VMSTATE_UINT16(smi_addr, RTL8370MState),
        VMSTATE_UINT16(smi_data, RTL8370MState),
        VMSTATE_END_OF_LIST()
    }
};

static int econet_switch_post_load(void *opaque, int version_id)
{
    EconetSwitchState *s = opaque;

    /* Force the DRAM flow table to be rescanned from guest memory. */
    s->ppe_dram_refresh_ns = 0;
    econet_fe_post_load(s);
    return 0;
}

static const VMStateDescription econet_switch_vmsd = {
    .name = TYPE_ECONET_SWITCH,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = econet_switch_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, EconetSwitchState,
                             ECONET_SWITCH_MMIO_SIZE / sizeof(uint32_t)),
        VMSTATE_STRUCT(chip, EconetSwitchState, 0, vmstate_rtl8370m,
                       RTL8370MState),
        VMSTATE_STRUCT(core, EconetSwitchState, 0, vmstate_switch_core,
                       SwitchCore),
        VMSTATE_STRUCT_VARRAY_POINTER_KNOWN(core.ports, EconetSwitchState,
                                            ECONET_CORE_NUM_PORTS, 0,
                                            vmstate_switch_core_port,
                                            SwitchCorePort),
        VMSTATE_UINT32(pbus_page, EconetSwitchState),
        VMSTATE_UINT32(pbus_latch, EconetSwitchState),
        VMSTATE_UINT32_ARRAY(vlan_wadv1, EconetSwitchState,
                             ECONET_SW_VLAN_NUM),
        VMSTATE_UINT32_ARRAY(vlan_port_code, EconetSwitchState,
                             ECONET_SW_VLAN_NUM),
        VMSTATE_UINT16_ARRAY(vlan_pvid, EconetSwitchState, ECONET_SW_PORT_NUM),
        VMSTATE_UINT32(vlan_stage1, EconetSwitchState),
        VMSTATE_UINT32(vlan_stage2, EconetSwitchState),
        VMSTATE_BOOL_ARRAY(port_enabled, EconetSwitchState, ECONET_SW_PORT_NUM),
        VMSTATE_BOOL_ARRAY(port_egress_tagged, EconetSwitchState,
                           ECONET_SW_PORT_NUM),
        VMSTATE_UINT8_ARRAY(port_matrix, EconetSwitchState,
                            ECONET_SW_PORT_NUM),
        VMSTATE_UINT8_2DARRAY(ppe_foe, EconetSwitchState, ECONET_PPE_ENTRIES,
                              ECONET_PPE_ENTRY_SIZE),
        VMSTATE_UINT8_ARRAY(ppe_bound, EconetSwitchState,
                            ECONET_PPE_ENTRIES / 8),
        VMSTATE_UINT16_ARRAY(ppe_dram_index, EconetSwitchState,
                             ECONET_PPE_DRAM_INDEX_MAX),
        VMSTATE_UINT32(ppe_dram_index_num, EconetSwitchState),
        VMSTATE_INT64(ppe_dram_refresh_ns, EconetSwitchState),
        VMSTATE_UINT64(ppe_hits, EconetSwitchState),
        VMSTATE_UINT32(c45_dev, EconetSwitchState),
        VMSTATE_UINT32(c45_phy, EconetSwitchState),
        VMSTATE_UINT32(c45_addr, EconetSwitchState),
        VMSTATE_BOOL(c45_valid, EconetSwitchState),
        VMSTATE_INT32(intr_mmd_state, EconetSwitchState),
        VMSTATE_UINT16(intr_mmd_dev, EconetSwitchState),
        VMSTATE_UINT16(intr_mmd_addr, EconetSwitchState),
        VMSTATE_STRUCT(qdma, EconetSwitchState, 0, vmstate_econet_qdma,
                       EconetQdmaState),
        VMSTATE_STRUCT_ARRAY(phy, EconetSwitchState, ECONET_SWITCH_PHY_NUM, 1,
                             vmstate_econet_phy, EconetPhyState),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_switch_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = econet_switch_realize;
    device_class_set_legacy_reset(dc, econet_switch_reset);
    dc->vmsd = &econet_switch_vmsd;
    dc->desc = "EcoNet EN7523 frame-engine MDIO window with RTL8367SC switch";
}

static const TypeInfo econet_switch_info = {
    .name          = TYPE_ECONET_SWITCH,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(EconetSwitchState),
    .instance_init = econet_switch_instance_init,
    .class_init    = econet_switch_class_init,
};

static void econet_switch_register_types(void)
{
    type_register_static(&econet_switch_info);
}

type_init(econet_switch_register_types)
