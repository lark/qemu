/*
 * Atheros AR7xxx/AR9xxx/QCA956x GPIO controller emulation
 *
 * Register block at 0x18040000, AR934x-style as used by the Linux ath79 GPIO
 * driver: OE/IN/OUT/SET/CLEAR at 0x00..0x10, the INT enable/type/polarity/
 * pending/mask group at 0x14..0x24, STRAP at 0x28 and the function mux at
 * 0x2c..0x6c.  The aggregated IRQ feeds MISC interrupt bit 2, which the
 * kernel's ath79_gpio_irq_handler dispatches by reading INT_PENDING.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "hw/gpio/ath79_gpio.h"

#define AR71XX_GPIO_REG_OE           0x00
#define AR71XX_GPIO_REG_IN           0x04
#define AR71XX_GPIO_REG_OUT          0x08
#define AR71XX_GPIO_REG_SET          0x0c
#define AR71XX_GPIO_REG_CLEAR        0x10
#define AR71XX_GPIO_REG_INT          0x14
#define AR71XX_GPIO_REG_INT_TYPE     0x18
#define AR71XX_GPIO_REG_INT_POLARITY 0x1c
#define AR71XX_GPIO_REG_INT_PENDING  0x20
#define AR71XX_GPIO_REG_INT_MASK     0x24
#define AR71XX_GPIO_REG_STRAP        0x28
#define AR934X_GPIO_REG_OUT_FUNC0    0x2c
#define AR934X_GPIO_REG_OUT_FUNC5    0x40
#define AR934X_GPIO_REG_FUNC         0x6c

/* Recompute the aggregated IRQ level: fire while any enabled pin pending. */
static void ath79_gpio_update(Ath79GpioState *s)
{
    qemu_set_irq(s->irq, (s->int_pending & s->int_en) != 0);
}

/*
 * On AR71xx/AR724x/AR913x: OE bit = 1 -> output, OE bit = 0 -> input.
 * On AR934x/QCA953x/QCA956x: OE bit = 0 -> output, OE bit = 1 -> input (inverted).
 */
static inline uint32_t ath79_gpio_output_mask(Ath79GpioState *s)
{
    return s->oe_inverted ? ~s->oe : s->oe;
}

static inline uint32_t ath79_gpio_input_mask(Ath79GpioState *s)
{
    return s->oe_inverted ? s->oe : ~s->oe;
}

/*
 * Emit per-pin output IRQs for any pin whose effective level changed.
 * Effective level follows open-drain semantics:
 *   output pin -> driven OUT value
 *   input pin  -> 1 (high-Z, pulled high externally)
 */
static void ath79_gpio_emit_pin_outputs(Ath79GpioState *s)
{
    uint32_t out_mask = ath79_gpio_output_mask(s);
    uint32_t in_mask = ath79_gpio_input_mask(s);
    uint32_t effective = (s->out & out_mask) | in_mask;
    uint32_t changed = effective ^ s->pin_out_emitted;
    int i;

    /* Only consider implemented pins */
    uint32_t mask = (s->ngpios >= 32) ? ~0u : ((1u << s->ngpios) - 1);
    changed &= mask;

    while (changed) {
        i = ctz32(changed);
        int level = (effective >> i) & 1;
        qemu_set_irq(s->pin_out[i], level);
        s->pin_out_emitted ^= (1u << i);
        changed &= ~(1u << i);
    }
}

/*
 * Input handler: an external device (e.g. gpio_i2c) drives a GPIO pin.
 * Update the corresponding bit in s->in so the guest can read it back
 * via the IN register when the pin is configured as input (OE=0).
 */
static void ath79_gpio_set_pin(void *opaque, int pin, int level)
{
    Ath79GpioState *s = opaque;

    if (level) {
        s->in |= (1u << pin);
    } else {
        s->in &= ~(1u << pin);
    }
}

/*
 * Effective input value: output pins read back the driven OUT value,
 * input pins reflect the external pin state stored in s->in.
 */
static uint32_t ath79_gpio_read_in(Ath79GpioState *s)
{
    return (s->in & ath79_gpio_input_mask(s)) |
           (s->out & ath79_gpio_output_mask(s));
}

static uint64_t ath79_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    Ath79GpioState *s = ATH79_GPIO(opaque);

    switch (addr) {
    case AR71XX_GPIO_REG_OE:           return s->oe;
    case AR71XX_GPIO_REG_IN:           return ath79_gpio_read_in(s);
    case AR71XX_GPIO_REG_OUT:          return s->out;
    case AR71XX_GPIO_REG_INT:          return s->int_en;
    case AR71XX_GPIO_REG_INT_TYPE:     return s->int_type;
    case AR71XX_GPIO_REG_INT_POLARITY: return s->int_polarity;
    case AR71XX_GPIO_REG_INT_PENDING:  return s->int_pending;
    case AR71XX_GPIO_REG_INT_MASK:     return s->int_mask;
    case AR71XX_GPIO_REG_STRAP:        return s->strap;
    case AR934X_GPIO_REG_FUNC:         return s->func;
    default:
        if (addr >= AR934X_GPIO_REG_OUT_FUNC0 &&
            addr <= AR934X_GPIO_REG_OUT_FUNC5 &&
            ((addr - AR934X_GPIO_REG_OUT_FUNC0) % 4 == 0)) {
            return s->out_func[(addr - AR934X_GPIO_REG_OUT_FUNC0) / 4];
        }
        qemu_log_mask(LOG_UNIMP, "ath79-gpio: unimplemented read  "
                      "(offset 0x%" HWADDR_PRIx ")\n", addr);
        return 0;
    }
}

static void ath79_gpio_write(void *opaque, hwaddr addr,
                             uint64_t val, unsigned size)
{
    Ath79GpioState *s = ATH79_GPIO(opaque);
    uint32_t mask = (s->ngpios >= 32) ? ~0u : ((1u << s->ngpios) - 1);
    uint32_t v = (uint32_t)val & mask;

    switch (addr) {
    case AR71XX_GPIO_REG_OE:
        s->oe = v;
        ath79_gpio_emit_pin_outputs(s);
        break;
    case AR71XX_GPIO_REG_OUT:
        s->out = v;
        ath79_gpio_emit_pin_outputs(s);
        break;
    case AR71XX_GPIO_REG_SET:
        s->out |= v;
        ath79_gpio_emit_pin_outputs(s);
        break;
    case AR71XX_GPIO_REG_CLEAR:
        s->out &= ~v;
        ath79_gpio_emit_pin_outputs(s);
        break;
    case AR71XX_GPIO_REG_INT:
        s->int_en = v;
        break;
    case AR71XX_GPIO_REG_INT_TYPE:
        s->int_type = v;
        break;
    case AR71XX_GPIO_REG_INT_POLARITY:
        s->int_polarity = v;
        break;
    case AR71XX_GPIO_REG_INT_PENDING:
        /* clear-where-zero: a 0 bit clears pending, a 1 bit preserves it */
        s->int_pending &= v;
        break;
    case AR71XX_GPIO_REG_INT_MASK:
        s->int_mask = v;
        break;
    case AR934X_GPIO_REG_FUNC:
        s->func = v;
        break;
    default:
        if (addr >= AR934X_GPIO_REG_OUT_FUNC0 &&
            addr <= AR934X_GPIO_REG_OUT_FUNC5 &&
            ((addr - AR934X_GPIO_REG_OUT_FUNC0) % 4 == 0)) {
            s->out_func[(addr - AR934X_GPIO_REG_OUT_FUNC0) / 4] = v;
            break;
        }
        qemu_log_mask(LOG_UNIMP, "ath79-gpio: unimplemented write "
                      "(offset 0x%" HWADDR_PRIx ", value 0x%" PRIx64 ")\n",
                      addr, val);
        return;
    }

    ath79_gpio_update(s);
}

static const MemoryRegionOps ath79_gpio_ops = {
    .read  = ath79_gpio_read,
    .write = ath79_gpio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ath79_gpio_reset_hold(Object *obj, ResetType type)
{
    Ath79GpioState *s = ATH79_GPIO(obj);

    s->oe = 0;
    s->out = 0;
    /*
     * Input pins float high when undriven; active-low buttons (e.g. the
     * reset button on gpio 1) thus read as not-pressed at reset.
     */
    s->in = (s->ngpios >= 32) ? ~0u : ((1u << s->ngpios) - 1);
    s->int_en = 0;
    s->int_type = 0;
    s->int_polarity = 0;
    s->int_pending = 0;
    s->int_mask = 0;
    s->strap = 0;
    memset(s->out_func, 0, sizeof(s->out_func));
    s->func = 0;

    /* All pins high-Z (OE=0) -> effective level 1 for every pin */
    s->pin_out_emitted = ~0u;
}

static void ath79_gpio_realize(DeviceState *dev, Error **errp)
{
    Ath79GpioState *s = ATH79_GPIO(dev);

    if (s->ngpios == 0 || s->ngpios > ATH79_GPIO_MAX) {
        error_setg(errp, "ath79-gpio: ngpios must be 1..%u", ATH79_GPIO_MAX);
        return;
    }

    memory_region_init_io(&s->mmio, OBJECT(dev), &ath79_gpio_ops, s,
                          TYPE_ATH79_GPIO, ATH79_GPIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);

    /* Per-pin GPIO output/input for bridging to external devices (e.g. I2C) */
    qdev_init_gpio_out(dev, s->pin_out, s->ngpios);
    qdev_init_gpio_in(dev, ath79_gpio_set_pin, s->ngpios);
}

static const Property ath79_gpio_properties[] = {
    DEFINE_PROP_UINT32("ngpios", Ath79GpioState, ngpios, 23),
    DEFINE_PROP_BOOL("oe-inverted", Ath79GpioState, oe_inverted, false),
};

static const VMStateDescription vmstate_ath79_gpio = {
    .name = TYPE_ATH79_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(oe, Ath79GpioState),
        VMSTATE_UINT32(in, Ath79GpioState),
        VMSTATE_UINT32(out, Ath79GpioState),
        VMSTATE_UINT32(int_en, Ath79GpioState),
        VMSTATE_UINT32(int_type, Ath79GpioState),
        VMSTATE_UINT32(int_polarity, Ath79GpioState),
        VMSTATE_UINT32(int_pending, Ath79GpioState),
        VMSTATE_UINT32(int_mask, Ath79GpioState),
        VMSTATE_UINT32(strap, Ath79GpioState),
        VMSTATE_UINT32_ARRAY(out_func, Ath79GpioState, 6),
        VMSTATE_UINT32(func, Ath79GpioState),
        VMSTATE_END_OF_LIST()
    }
};

static void ath79_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = ath79_gpio_realize;
    dc->vmsd = &vmstate_ath79_gpio;
    device_class_set_props(dc, ath79_gpio_properties);
    rc->phases.hold = ath79_gpio_reset_hold;
}

static const TypeInfo ath79_gpio_info = {
    .name          = TYPE_ATH79_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Ath79GpioState),
    .class_init    = ath79_gpio_class_init,
};

static void ath79_gpio_register_types(void)
{
    type_register_static(&ath79_gpio_info);
}

type_init(ath79_gpio_register_types)
