/*
 * Atheros AR7xxx/AR9xxx/QCA956x MISC interrupt controller emulation
 *
 * Implements the "qca,ar7240-misc-intc" compatible block: a simple
 * status/enable pair that aggregates up to 32 peripheral interrupt
 * sources into one output line (wired to MIPS CPU IP6).
 *
 * The STATUS register uses clear-where-zero write semantics to match
 * the Linux ar724x_misc_irq_ack() handler, which read-modify-writes a
 * zero bit to clear the acked interrupt.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/intc/ath79_misc_intc.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"

#define ATH79_MISC_INT_STATUS  0x00
#define ATH79_MISC_INT_ENABLE  0x04

static void ath79_misc_intc_update(ATH79MiscIntcState *s)
{
    qemu_set_irq(s->out, (s->status & s->enable) != 0);
}

static uint64_t ath79_misc_intc_read(void *opaque, hwaddr addr, unsigned size)
{
    ATH79MiscIntcState *s = ATH79_MISC_INTC(opaque);

    switch (addr) {
    case ATH79_MISC_INT_STATUS:
        return s->status;
    case ATH79_MISC_INT_ENABLE:
        return s->enable;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "ath79-misc-intc: unsupported read offset 0x%"
                      HWADDR_PRIx "\n", addr);
        return 0;
    }
}

static void ath79_misc_intc_write(void *opaque, hwaddr addr,
                               uint64_t val, unsigned size)
{
    ATH79MiscIntcState *s = ATH79_MISC_INTC(opaque);

    switch (addr) {
    case ATH79_MISC_INT_STATUS:
        /* clear-where-zero: a 0 bit clears pending, a 1 bit preserves it */
        s->status &= (uint32_t)val;
        break;
    case ATH79_MISC_INT_ENABLE:
        s->enable = (uint32_t)val;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "ath79-misc-intc: unsupported write offset 0x%"
                      HWADDR_PRIx "\n", addr);
        return;
    }

    ath79_misc_intc_update(s);
}

static const MemoryRegionOps ath79_misc_intc_ops = {
    .read  = ath79_misc_intc_read,
    .write = ath79_misc_intc_write,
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

static void ath79_misc_intc_set_irq(void *opaque, int n, int level)
{
    ATH79MiscIntcState *s = ATH79_MISC_INTC(opaque);

    if (n < 0 || n >= 32) {
        return;
    }

    if (level) {
        s->status |= (1u << n);
    } else {
        s->status &= ~(1u << n);
    }

    ath79_misc_intc_update(s);
}

static void ath79_misc_intc_reset_hold(Object *obj, ResetType type)
{
    ATH79MiscIntcState *s = ATH79_MISC_INTC(obj);

    s->status = 0;
    s->enable = 0;
}

static void ath79_misc_intc_init(Object *obj)
{
    ATH79MiscIntcState *s = ATH79_MISC_INTC(obj);

    memory_region_init_io(&s->iomem, obj, &ath79_misc_intc_ops, s,
                          "ath79-misc-intc", ATH79_MISC_INTC_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);

    qdev_init_gpio_in(DEVICE(s), ath79_misc_intc_set_irq, 32);
    sysbus_init_irq(SYS_BUS_DEVICE(s), &s->out);
}

static const VMStateDescription vmstate_ath79_misc_intc = {
    .name = "ath79-misc-intc",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(status, ATH79MiscIntcState),
        VMSTATE_UINT32(enable, ATH79MiscIntcState),
        VMSTATE_END_OF_LIST()
    }
};

static void ath79_misc_intc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_ath79_misc_intc;
    rc->phases.hold = ath79_misc_intc_reset_hold;
}

static const TypeInfo ath79_misc_intc_info = {
    .name          = TYPE_ATH79_MISC_INTC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ATH79MiscIntcState),
    .instance_init = ath79_misc_intc_init,
    .class_init    = ath79_misc_intc_class_init,
};

static void ath79_misc_intc_register_types(void)
{
    type_register_static(&ath79_misc_intc_info);
}

type_init(ath79_misc_intc_register_types)
