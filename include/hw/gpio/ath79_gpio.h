/*
 * Atheros AR7xxx/AR9xxx/QCA956x GPIO controller at 0x18040000.
 * The single aggregated IRQ output feeds MISC interrupt bit 2.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_ATH79_GPIO_H
#define HW_GPIO_ATH79_GPIO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_ATH79_GPIO "ath79-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(Ath79GpioState, ATH79_GPIO)

#define ATH79_GPIO_BASE  0x18040000   /* AR71XX_GPIO_BASE */
#define ATH79_GPIO_SIZE  0x100        /* AR71XX_GPIO_SIZE */

#define ATH79_GPIO_MAX  32   /* fixed storage; largest SoC needs 23 pins */

struct Ath79GpioState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    qemu_irq irq;               /* aggregated IRQ -> MISC INTC bit 2 */

    uint32_t ngpios;            /* property: number of implemented pins */

    /* Register file (offsets from AR71XX_GPIO_BASE) */
    uint32_t oe;                /* 0x00: output enable (1 = output)        */
    uint32_t in;                /* 0x04: input value (pin state)           */
    uint32_t out;               /* 0x08: output value                      */
    /* 0x0c SET and 0x10 CLEAR are write-only; handled in-line           */
    uint32_t int_en;            /* 0x14: interrupt enable mask             */
    uint32_t int_type;          /* 0x18: 0 = level, 1 = edge               */
    uint32_t int_polarity;      /* 0x1c: 0 = low/falling, 1 = high/rising  */
    uint32_t int_pending;       /* 0x20: pending (write-1-to-clear)        */
    uint32_t int_mask;          /* 0x24: interrupt mask                    */
    uint32_t strap;             /* 0x28: bootstrap pins (read-only)        */
    uint32_t out_func[6];       /* 0x2c..0x40: output function mux         */
    uint32_t func;              /* 0x6c: function override                 */

    /* Per-pin output IRQs for external observers (e.g. gpio_i2c); effective
     * level is open-drain: OE=1 -> OUT bit, OE=0 -> 1 (high-Z pull-up). */
    qemu_irq  pin_out[ATH79_GPIO_MAX];
    uint32_t  pin_out_emitted;  /* last emitted level per pin (bitmask)    */

    bool      oe_inverted;      /* AR934x+: OE=0 output, OE=1 input        */
};

#endif /* HW_GPIO_ATH79_GPIO_H */
