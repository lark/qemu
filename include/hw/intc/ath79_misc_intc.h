/*
 * Atheros AR7xxx/AR9xxx/QCA956x MISC interrupt controller ("ar7240-misc-intc"):
 * STATUS (write clear-where-zero) at +0x00, ENABLE at +0x04 of 0x18060010;
 * the ORed output is routed to MIPS CPU interrupt IP6.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_ATH79_MISC_INTC_H
#define HW_INTC_ATH79_MISC_INTC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_ATH79_MISC_INTC "ath79-misc-intc"
OBJECT_DECLARE_SIMPLE_TYPE(ATH79MiscIntcState, ATH79_MISC_INTC)

/* MMIO base within the RESET block (absolute 0x18060010) */
#define ATH79_MISC_INTC_BASE  0x18060010
#define ATH79_MISC_INTC_SIZE  0x8

/* Bit assignments match Linux ar71xx_regs.h */

struct ATH79MiscIntcState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;

    uint32_t status;
    uint32_t enable;

    qemu_irq out;   /* routed to MIPS CPU IP6 */
};

#endif /* HW_INTC_ATH79_MISC_INTC_H */
