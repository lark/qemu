/*
 * Realtek RTL8370M 8-port 10/100/1000M Ethernet switch -- register model
 *
 * Exposes the SMI indirect-access protocol used by the kernel rtl8370m driver:
 * reg23 selects the switch register, reg24 carries the write data, reg21
 * commits or latches, reg25 returns the read value and reg31 selects the page
 * (absorbed).  The 16-bit register image is write-after-read consistent so the
 * VLAN MC/PVID read-modify-write sequences take the driver's success path.
 * The platform MDIO controller routes PHY address 0 here via
 * rtl8370m_smi_read/rtl8370m_smi_write.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_RTL8370M_H
#define HW_NET_RTL8370M_H

#include "qemu/osdep.h"

/* Address space: page 0 (0x0000-0x0fff) plus the port-extension page
 * (0x2000-0x2fff) are both live without a separate page-switch, so keep a
 * 0x4000-entry mirror and mask with 0x3fff.  Note a bare &0x1fff mask would
 * alias 0x2000+ onto 0x0000+ and corrupt unrelated registers. */
#define RTL8370M_REGS      0x4000

typedef struct {
    /* Switch register image (16-bit, write-after-read consistent). */
    uint16_t regs[RTL8370M_REGS];
    /* SMI indirect-protocol state. */
    uint16_t smi_addr;          /* indirect address (reg23) */
    uint16_t smi_data;          /* indirect data (reg24) */
} RTL8370MState;

void rtl8370m_reset(RTL8370MState *s);

/* SMI indirect protocol entry points (called by the platform MDIO layer
 * for phy addr 0).  reg is the Clause-22 register number (0..31). */
void rtl8370m_smi_write(RTL8370MState *s, uint8_t reg, uint16_t data);
uint16_t rtl8370m_smi_read(RTL8370MState *s, uint8_t reg);

/* Convenience: direct register access (used by unit tests / data plane). */
uint16_t rtl8370m_get_reg(RTL8370MState *s, uint16_t addr);
void rtl8370m_set_reg(RTL8370MState *s, uint16_t addr, uint16_t val);

#endif /* HW_NET_RTL8370M_H */
