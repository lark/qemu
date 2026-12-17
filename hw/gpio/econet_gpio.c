/*
 * EcoNet EN7523 GPIO controller.
 *
 * See include/hw/gpio/econet_gpio.h for the register layout and the pin
 * model.  The vendor kernel only uses the MODE/DATA/OE registers through
 * tcledctrl and the GPIO bit-banged I2C helper, but the interrupt logic is
 * modelled as well so the block is usable as a real GPIO controller.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/gpio/econet_gpio.h"

/* MODE/EDGE/LEVEL registers, one per group of 16 pins. */
static const hwaddr econet_gpio_mode_reg[4] = {
    ECONET_GPIO_MODE0, ECONET_GPIO_MODE1,
    ECONET_GPIO_MODE2, ECONET_GPIO_MODE3,
};
static const hwaddr econet_gpio_edge_reg[4] = {
    ECONET_GPIO_EDGE0, ECONET_GPIO_EDGE1,
    ECONET_GPIO_EDGE2, ECONET_GPIO_EDGE3,
};
static const hwaddr econet_gpio_level_reg[4] = {
    ECONET_GPIO_LEVEL0, ECONET_GPIO_LEVEL1,
    ECONET_GPIO_LEVEL2, ECONET_GPIO_LEVEL3,
};

static uint32_t econet_gpio_reg(EconetGpioState *s, hwaddr offset)
{
    return s->regs[offset / ECONET_GPIO_REG_SIZE];
}

static void econet_gpio_set_reg(EconetGpioState *s, hwaddr offset,
                                uint32_t value)
{
    s->regs[offset / ECONET_GPIO_REG_SIZE] = value;
}

/* Pins muxed as GPIO (MODE field zero) in a 64-bit mask. */
static uint64_t econet_gpio_func_mask(EconetGpioState *s)
{
    uint64_t mask = 0;
    unsigned pin;

    for (pin = 0; pin < ECONET_GPIO_NUM_PINS; pin++) {
        uint32_t mode = econet_gpio_reg(s,
                                        econet_gpio_mode_reg[pin /
                                            ECONET_GPIO_PINS_PER_CFG]);
        unsigned shift = 2 * (pin % ECONET_GPIO_PINS_PER_CFG);

        if (((mode >> shift) & 0x3) == 0) {
            mask |= 1ull << pin;
        }
    }

    return mask;
}

static uint64_t econet_gpio_oe_mask(EconetGpioState *s)
{
    return ((uint64_t)econet_gpio_reg(s, ECONET_GPIO_OE1) << 32) |
           econet_gpio_reg(s, ECONET_GPIO_OE0);
}

/*
 * DATA reads back the external level for input pins and the output latch
 * for pins that drive the line.
 */
static uint32_t econet_gpio_data(EconetGpioState *s, int bank)
{
    uint64_t func = econet_gpio_func_mask(s);
    uint64_t oe = econet_gpio_oe_mask(s);
    uint64_t latch = ((uint64_t)econet_gpio_reg(s, ECONET_GPIO_DATA1) << 32) |
                     econet_gpio_reg(s, ECONET_GPIO_DATA0);
    uint64_t in = ((uint64_t)s->in_level[1] << 32) | s->in_level[0];

    uint64_t merged = (((in & ~oe) | (latch & oe)) & func) |
                      (latch & ~func);

    return (uint32_t)(merged >> (bank * 32));
}

static void econet_gpio_update_outputs(EconetGpioState *s)
{
    uint64_t driven = econet_gpio_reg(s, ECONET_GPIO_DATA0) |
                      ((uint64_t)econet_gpio_reg(s, ECONET_GPIO_DATA1) << 32);

    driven &= econet_gpio_oe_mask(s) & econet_gpio_func_mask(s);

    for (unsigned pin = 0; pin < ECONET_GPIO_NUM_PINS; pin++) {
        qemu_set_irq(s->out[pin], (driven >> pin) & 1);
    }
}

static void econet_gpio_update_irq(EconetGpioState *s)
{
    if (s->irq) {
        qemu_set_irq(s->irq, (s->status[0] | s->status[1]) != 0);
    }
}

/* Re-evaluate level triggers for every input pin. */
static void econet_gpio_level_scan(EconetGpioState *s)
{
    uint64_t func = econet_gpio_func_mask(s);
    uint64_t oe = econet_gpio_oe_mask(s);
    unsigned pin;

    for (pin = 0; pin < ECONET_GPIO_NUM_PINS; pin++) {
        uint32_t level_cfg = econet_gpio_reg(s,
                                             econet_gpio_level_reg[pin /
                                                 ECONET_GPIO_PINS_PER_CFG]);
        unsigned shift = 2 * (pin % ECONET_GPIO_PINS_PER_CFG);
        unsigned trig = (level_cfg >> shift) & 0x3;
        bool high = (s->in_level[pin / 32] >> (pin % 32)) & 1;
        bool fire = false;

        if (!(func & (1ull << pin)) || (oe & (1ull << pin))) {
            continue;
        }
        if ((trig & ECONET_GPIO_TRIG_RISE_OR_HIGH) && high) {
            fire = true;
        }
        if ((trig & ECONET_GPIO_TRIG_FALL_OR_LOW) && !high) {
            fire = true;
        }
        if (fire) {
            s->status[pin / 32] |= 1u << (pin % 32);
        }
    }

    econet_gpio_update_irq(s);
}

/* External input line changed. */
static void econet_gpio_input(void *opaque, int line, int level)
{
    EconetGpioState *s = ECONET_GPIO(opaque);
    unsigned bank = line / 32;
    unsigned bit = line % 32;
    uint32_t edge_cfg = econet_gpio_reg(s,
                                        econet_gpio_edge_reg[line /
                                            ECONET_GPIO_PINS_PER_CFG]);
    uint32_t level_cfg = econet_gpio_reg(s,
                                         econet_gpio_level_reg[line /
                                             ECONET_GPIO_PINS_PER_CFG]);
    uint64_t func = econet_gpio_func_mask(s);
    uint64_t oe = econet_gpio_oe_mask(s);
    unsigned shift = 2 * (line % ECONET_GPIO_PINS_PER_CFG);
    unsigned edgetrig = (edge_cfg >> shift) & 0x3;
    unsigned leveltrig = (level_cfg >> shift) & 0x3;
    bool new_level = !!level;
    bool old_level = (s->in_level[bank] >> bit) & 1;
    bool fire = false;

    s->in_level[bank] = deposit32(s->in_level[bank], bit, 1, new_level);

    if (!(func & (1ull << line)) || (oe & (1ull << line))) {
        return;
    }

    if ((edgetrig & ECONET_GPIO_TRIG_RISE_OR_HIGH) &&
        new_level && !old_level) {
        fire = true;
    }
    if ((edgetrig & ECONET_GPIO_TRIG_FALL_OR_LOW) &&
        !new_level && old_level) {
        fire = true;
    }
    if ((leveltrig & ECONET_GPIO_TRIG_RISE_OR_HIGH) && new_level) {
        fire = true;
    }
    if ((leveltrig & ECONET_GPIO_TRIG_FALL_OR_LOW) && !new_level) {
        fire = true;
    }

    if (fire) {
        s->status[bank] |= 1u << bit;
        econet_gpio_update_irq(s);
    }
}

static uint64_t econet_gpio_read(void *opaque, hwaddr offset, unsigned size)
{
    EconetGpioState *s = ECONET_GPIO(opaque);

    switch (offset) {
    case ECONET_GPIO_DATA0:
        return econet_gpio_data(s, 0);
    case ECONET_GPIO_DATA1:
        return econet_gpio_data(s, 1);
    case ECONET_GPIO_INT0:
        return s->status[0];
    case ECONET_GPIO_INT1:
        return s->status[1];
    default:
        break;
    }

    if (offset >= ECONET_GPIO_MMIO_SIZE ||
        (offset & (ECONET_GPIO_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    return econet_gpio_reg(s, offset);
}

static void econet_gpio_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    EconetGpioState *s = ECONET_GPIO(opaque);

    if (offset >= ECONET_GPIO_MMIO_SIZE ||
        (offset & (ECONET_GPIO_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    switch (offset) {
    case ECONET_GPIO_INT0:
        s->status[0] &= ~(uint32_t)value;
        econet_gpio_update_irq(s);
        return;
    case ECONET_GPIO_INT1:
        s->status[1] &= ~(uint32_t)value;
        econet_gpio_update_irq(s);
        return;
    case ECONET_GPIO_DATA0:
    case ECONET_GPIO_DATA1:
    case ECONET_GPIO_OE0:
    case ECONET_GPIO_OE1:
    case ECONET_GPIO_MODE0:
    case ECONET_GPIO_MODE1:
    case ECONET_GPIO_MODE2:
    case ECONET_GPIO_MODE3:
        econet_gpio_set_reg(s, offset, value);
        econet_gpio_update_outputs(s);
        if (offset == ECONET_GPIO_OE0 || offset == ECONET_GPIO_OE1) {
            econet_gpio_level_scan(s);
        }
        return;
    case ECONET_GPIO_EDGE0:
    case ECONET_GPIO_EDGE1:
    case ECONET_GPIO_EDGE2:
    case ECONET_GPIO_EDGE3:
        econet_gpio_set_reg(s, offset, value);
        return;
    case ECONET_GPIO_LEVEL0:
    case ECONET_GPIO_LEVEL1:
    case ECONET_GPIO_LEVEL2:
    case ECONET_GPIO_LEVEL3:
        econet_gpio_set_reg(s, offset, value);
        econet_gpio_level_scan(s);
        return;
    default:
        econet_gpio_set_reg(s, offset, value);
        return;
    }
}

static const MemoryRegionOps econet_gpio_ops = {
    .read = econet_gpio_read,
    .write = econet_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void econet_gpio_reset(DeviceState *dev)
{
    EconetGpioState *s = ECONET_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->status, 0, sizeof(s->status));
    /*
     * The board pulls every pin up.  An undriven input therefore reads high,
     * which also keeps the bit-banged I2C helper on the PSE pins idle.
     */
    memset(s->in_level, 0xff, sizeof(s->in_level));
    econet_gpio_update_outputs(s);
    econet_gpio_update_irq(s);
}

static void econet_gpio_realize(DeviceState *dev, Error **errp)
{
    EconetGpioState *s = ECONET_GPIO(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &econet_gpio_ops, s,
                          TYPE_ECONET_GPIO, ECONET_GPIO_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);

    qdev_init_gpio_in_named(dev, econet_gpio_input, "gpio-in",
                            ECONET_GPIO_NUM_PINS);
    qdev_init_gpio_out_named(dev, s->out, "gpio-out",
                             ECONET_GPIO_NUM_PINS);
    sysbus_init_irq(sbd, &s->irq);
}

static int econet_gpio_post_load(void *opaque, int version_id)
{
    EconetGpioState *s = opaque;

    econet_gpio_update_outputs(s);
    econet_gpio_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_econet_gpio = {
    .name = TYPE_ECONET_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = econet_gpio_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, EconetGpioState, ECONET_GPIO_NUM_REGS),
        VMSTATE_UINT32_ARRAY(status, EconetGpioState, ECONET_GPIO_NUM_BANKS),
        VMSTATE_UINT32_ARRAY(in_level, EconetGpioState, ECONET_GPIO_NUM_BANKS),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = econet_gpio_realize;
    device_class_set_legacy_reset(dc, econet_gpio_reset);
    dc->vmsd = &vmstate_econet_gpio;
    /* Pins are wired by the SoC, not by -device. */
    dc->user_creatable = false;
    dc->desc = "EcoNet EN7523 GPIO controller (2 banks, pins and interrupts)";
}

static const TypeInfo econet_gpio_info = {
    .name          = TYPE_ECONET_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(EconetGpioState),
    .class_init    = econet_gpio_class_init,
};

static void econet_gpio_register_types(void)
{
    type_register_static(&econet_gpio_info);
}

type_init(econet_gpio_register_types)
