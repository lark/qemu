/*
 * Realtek RTL8370M 8-port 10/100/1000M Ethernet switch -- register model
 *
 * See include/hw/net/rtl8370m.h for the interface contract and the SMI
 * indirect-access protocol implemented here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/rtl8370m.h"

void rtl8370m_reset(RTL8370MState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->smi_addr = 0;
    s->smi_data = 0;
}

/* reg23 (indirect address) / reg24 (indirect data) are captured as 16-bit
 * values; reg21==3 commits a write of smi_data to smi_addr.  reg31 is the
 * page select: the driver always writes 0x0e (page 0 semantics), and since
 * the 0x2000+ port page is a distinct address range no page state is kept. */
void rtl8370m_smi_write(RTL8370MState *s, uint8_t reg, uint16_t data)
{
    switch (reg) {
    case 23:
        s->smi_addr = data;
        break;
    case 24:
        s->smi_data = data;
        break;
    case 21:
        if (data == 3) {
            s->regs[s->smi_addr & (RTL8370M_REGS - 1)] = s->smi_data;
        }
        break;
    default:
        break;
    }
}

/* reg25 returns the register addressed by the last reg23 write; any other
 * register reads 0 (the driver only reads reg25). */
uint16_t rtl8370m_smi_read(RTL8370MState *s, uint8_t reg)
{
    if (reg == 25) {
        return s->regs[s->smi_addr & (RTL8370M_REGS - 1)];
    }
    return 0;
}

uint16_t rtl8370m_get_reg(RTL8370MState *s, uint16_t addr)
{
    return s->regs[addr & (RTL8370M_REGS - 1)];
}

void rtl8370m_set_reg(RTL8370MState *s, uint16_t addr, uint16_t val)
{
    s->regs[addr & (RTL8370M_REGS - 1)] = val;
}
