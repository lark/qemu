/*
 * EcoNet EN7523 GPIO controller: two banks of 32 pins in one 0x100 register
 * window, with external level/drive qemu_irq arrays and a shared interrupt.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_ECONET_GPIO_H
#define HW_GPIO_ECONET_GPIO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define ECONET_GPIO_MMIO_SIZE 0x100
#define ECONET_GPIO_REG_SIZE  4
#define ECONET_GPIO_NUM_REGS  (ECONET_GPIO_MMIO_SIZE / ECONET_GPIO_REG_SIZE)

#define ECONET_GPIO_NUM_PINS       64
#define ECONET_GPIO_NUM_BANKS      2
/* Pins covered by one MODE/EDGE/LEVEL register. */
#define ECONET_GPIO_PINS_PER_CFG   16

#define ECONET_GPIO_MODE0   0x00
#define ECONET_GPIO_DATA0   0x04
#define ECONET_GPIO_INT0    0x08
#define ECONET_GPIO_EDGE0   0x0c
#define ECONET_GPIO_LEVEL0  0x10
#define ECONET_GPIO_OE0     0x14
#define ECONET_GPIO_MODE1   0x20
#define ECONET_GPIO_MODE2   0x60
#define ECONET_GPIO_MODE3   0x64
#define ECONET_GPIO_DATA1   0x70
#define ECONET_GPIO_OE1     0x78
#define ECONET_GPIO_INT1    0x7c
#define ECONET_GPIO_EDGE1   0x80
#define ECONET_GPIO_EDGE2   0x84
#define ECONET_GPIO_EDGE3   0x88
#define ECONET_GPIO_LEVEL1  0x8c
#define ECONET_GPIO_LEVEL2  0x90
#define ECONET_GPIO_LEVEL3  0x94

/* Trigger field values, shared by the EDGE and LEVEL registers. */
#define ECONET_GPIO_TRIG_RISE_OR_HIGH 0x1
#define ECONET_GPIO_TRIG_FALL_OR_LOW  0x2

#define TYPE_ECONET_GPIO "econet-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(EconetGpioState, ECONET_GPIO)

struct EconetGpioState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;
    qemu_irq out[ECONET_GPIO_NUM_PINS];

    /* MODE/DATA/OE/EDGE/LEVEL registers, indexed by offset / 4. */
    uint32_t regs[ECONET_GPIO_NUM_REGS];

    /* Interrupt status, one bit per pin, split by bank. */
    uint32_t status[ECONET_GPIO_NUM_BANKS];
    /* Level currently present on the external input lines. */
    uint32_t in_level[ECONET_GPIO_NUM_BANKS];
};

#endif /* HW_GPIO_ECONET_GPIO_H */
