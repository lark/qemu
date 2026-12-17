/*
 * EcoNet I2C slave with a byte addressed register file.
 *
 * See include/hw/misc/econet_i2c_slave.h.  The slave latches the first
 * received byte as a register pointer and then streams the register file.
 * PSE controllers and their host bridge get the identification values the
 * vendor daemon expects; any other address is a plain register file, so a
 * board can attach whatever it needs without another device type.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/misc/econet_i2c_slave.h"

/* Values /bin/pse expects while probing the PSE controllers. */
#define PSE_REG_STATUS       0x41    /* 1: controller ready */
#define PSE_REG_PART_ID      0x43    /* high three bits set on new silicon */
#define PSE_REG_CHIP_ID      0x59    /* 'R' marks the new silicon */
#define PSE_REG_CHIP_STATE   0x2a    /* 0x66: PSE block initialised */
#define PSE_REG_READY        0xec    /* bit 2: host ready, bit 5: firmware up */

static const uint8_t econet_i2c_slave_presets[][2] = {
    { PSE_REG_STATUS,     0x01 },
    { PSE_REG_PART_ID,    0xe4 },
    { PSE_REG_CHIP_ID,    0x52 },
    { PSE_REG_CHIP_STATE, 0x66 },
    { PSE_REG_READY,      0x24 },
};

static void econet_i2c_slave_load_defaults(EconetI2cSlaveState *s)
{
    uint8_t addr = s->parent_obj.address;

    memset(s->mem, 0, sizeof(s->mem));

    if (addr >= 0x20 && addr <= 0x23) {
        /* RTL8239H-class PSE controller: "new silicon", ready. */
        for (size_t i = 0; i < ARRAY_SIZE(econet_i2c_slave_presets); i++) {
            s->mem[econet_i2c_slave_presets[i][0]] =
                econet_i2c_slave_presets[i][1];
        }
    }
    /* The host bridge at 0x60 keeps a zeroed register file. */

    s->ptr = 0;
    s->next_is_ptr = true;
}

static int econet_i2c_slave_event(I2CSlave *i2c, enum i2c_event event)
{
    EconetI2cSlaveState *s = ECONET_I2C_SLAVE(i2c);

    switch (event) {
    case I2C_START_SEND:
        /* A write transaction starts with the register pointer byte. */
        s->next_is_ptr = true;
        break;
    case I2C_START_RECV:
        /* Keep the pointer programmed by the preceding write. */
        s->next_is_ptr = false;
        break;
    case I2C_FINISH:
    case I2C_NACK:
        break;
    case I2C_START_SEND_ASYNC:
        return -1;
    }

    return 0;
}

static int econet_i2c_slave_send(I2CSlave *i2c, uint8_t data)
{
    EconetI2cSlaveState *s = ECONET_I2C_SLAVE(i2c);

    if (s->next_is_ptr) {
        s->ptr = data;
        s->next_is_ptr = false;
    } else {
        s->mem[s->ptr] = data;
        s->ptr = (s->ptr + 1) & (ECONET_I2C_SLAVE_SPACE - 1);
    }

    return 0;
}

static uint8_t econet_i2c_slave_recv(I2CSlave *i2c)
{
    EconetI2cSlaveState *s = ECONET_I2C_SLAVE(i2c);
    uint8_t data = s->mem[s->ptr];

    s->ptr = (s->ptr + 1) & (ECONET_I2C_SLAVE_SPACE - 1);
    return data;
}

static void econet_i2c_slave_reset(DeviceState *dev)
{
    econet_i2c_slave_load_defaults(ECONET_I2C_SLAVE(dev));
}

static void econet_i2c_slave_realize(DeviceState *dev, Error **errp)
{
    econet_i2c_slave_load_defaults(ECONET_I2C_SLAVE(dev));
}

static const VMStateDescription vmstate_econet_i2c_slave = {
    .name = TYPE_ECONET_I2C_SLAVE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(mem, EconetI2cSlaveState, ECONET_I2C_SLAVE_SPACE),
        VMSTATE_UINT16(ptr, EconetI2cSlaveState),
        VMSTATE_BOOL(next_is_ptr, EconetI2cSlaveState),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_i2c_slave_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);

    dc->realize = econet_i2c_slave_realize;
    device_class_set_legacy_reset(dc, econet_i2c_slave_reset);
    dc->vmsd = &vmstate_econet_i2c_slave;
    dc->user_creatable = false;
    dc->desc = "EcoNet I2C register-file slave (PSE controller)";

    sc->event = econet_i2c_slave_event;
    sc->send = econet_i2c_slave_send;
    sc->recv = econet_i2c_slave_recv;
}

static const TypeInfo econet_i2c_slave_info = {
    .name          = TYPE_ECONET_I2C_SLAVE,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(EconetI2cSlaveState),
    .class_init    = econet_i2c_slave_class_init,
};

static void econet_i2c_slave_register_types(void)
{
    type_register_static(&econet_i2c_slave_info);
}

type_init(econet_i2c_slave_register_types)
