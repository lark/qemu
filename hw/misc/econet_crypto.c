/*
 * EcoNet EN7523 EIP93 crypto block -- register stub.
 *
 * See include/hw/misc/econet_crypto.h for the scope of the model.  The
 * descriptor engine is not implemented, so no register access ever
 * completes a request: the completion interrupt line stays low and no done
 * bit is faked, which keeps the driver from consuming descriptors that were
 * never processed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/misc/econet_crypto.h"

static uint64_t econet_crypto_read(void *opaque, hwaddr offset, unsigned size)
{
    EconetCryptoState *s = ECONET_CRYPTO(opaque);

    if (offset >= ECONET_CRYPTO_MMIO_SIZE ||
        (offset & (ECONET_CRYPTO_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    return s->regs[offset / ECONET_CRYPTO_REG_SIZE];
}

static void econet_crypto_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    EconetCryptoState *s = ECONET_CRYPTO(opaque);

    if (offset >= ECONET_CRYPTO_MMIO_SIZE ||
        (offset & (ECONET_CRYPTO_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    s->regs[offset / ECONET_CRYPTO_REG_SIZE] = value;
}

static const MemoryRegionOps econet_crypto_ops = {
    .read = econet_crypto_read,
    .write = econet_crypto_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void econet_crypto_reset(DeviceState *dev)
{
    EconetCryptoState *s = ECONET_CRYPTO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[ECONET_CRYPTO_REVISION / ECONET_CRYPTO_REG_SIZE] =
        ECONET_CRYPTO_REVISION_EIP93;
    /* The descriptor engine never runs, so the completion line is idle. */
    if (s->irq) {
        qemu_set_irq(s->irq, 0);
    }
}

static void econet_crypto_realize(DeviceState *dev, Error **errp)
{
    EconetCryptoState *s = ECONET_CRYPTO(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &econet_crypto_ops, s,
                          TYPE_ECONET_CRYPTO, ECONET_CRYPTO_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    /* Completion line only; unimplemented engine never asserts it. */
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_econet_crypto = {
    .name = TYPE_ECONET_CRYPTO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, EconetCryptoState, ECONET_CRYPTO_NUM_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_crypto_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = econet_crypto_realize;
    device_class_set_legacy_reset(dc, econet_crypto_reset);
    dc->vmsd = &vmstate_econet_crypto;
    /* Board specific register block without a usable guest interface. */
    dc->user_creatable = false;
    dc->desc = "EcoNet EN7523 EIP93 crypto register stub";
}

static const TypeInfo econet_crypto_info = {
    .name          = TYPE_ECONET_CRYPTO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(EconetCryptoState),
    .class_init    = econet_crypto_class_init,
};

static void econet_crypto_register_types(void)
{
    type_register_static(&econet_crypto_info);
}

type_init(econet_crypto_register_types)
