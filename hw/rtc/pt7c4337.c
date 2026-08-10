/*
 * Pericom PT7C4337 I2C real-time clock emulation
 *
 * Copyright (c) 2026 Wang Jian <larkwang@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The PT7C4337 is a serial (I2C) real-time clock compatible with the
 * DS1337/DS1338 register layout used by OpenWrt's rtc-pt7c4338 driver:
 *
 *   0x00 seconds
 *   0x01 minutes
 *   0x02 hours
 *   0x03 day of week (1-7)
 *   0x04 date (day of month)
 *   0x05 month
 *   0x06 year
 *   0x07 control / status
 *
 * This emulation always reports the host's wall-clock time on reads.
 * Write operations (setting the time) are accepted (ACKed) but silently
 * ignored, so the guest clock always tracks the host clock.
 */

#include "qemu/osdep.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/bcd.h"
#include "qom/object.h"
#include "system/rtc.h"

/* Number of registers including the secondary register area. */
#define REG_SIZE 64

/* Flag definitions (register 2 / hours). */
#define HOURS_12 0x40
#define HOURS_PM 0x20

#define TYPE_PT7C4337 "pt7c4337"
OBJECT_DECLARE_SIMPLE_TYPE(PT7C4337State, PT7C4337)

struct PT7C4337State {
    I2CSlave parent_obj;

    uint8_t regs[REG_SIZE];
    int32_t ptr;
    bool addr_byte;

    /* Year-register encoding workaround (bool "year-workaround", default
     * false = normal two-digit BCD year like real hardware):
     *   false (RTL9607C/rtl8198d):  store now.tm_year % 100  (2026 -> 0x26).
     *     The Realtek rtc-pt7c4337 driver re-adds the century, so the full
     *     year-1900 value (0xC6) would make it compute 2126 and overflow
     *     the 32-bit time_t -> hwclock shows 1969-12-31 23:59:59.
     *   true  (ath79):              store now.tm_year (2026 -> 126 -> 0xC6).
     *     The ath79 kernel driver misreads the two-digit BCD year, so it
     *     needs the full year-1900 value stored instead. */
    bool year_workaround;
};

static const VMStateDescription vmstate_pt7c4337 = {
    .name = "pt7c4337",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, PT7C4337State),
        VMSTATE_UINT8_ARRAY(regs, PT7C4337State, REG_SIZE),
        VMSTATE_INT32(ptr, PT7C4337State),
        VMSTATE_BOOL(addr_byte, PT7C4337State),
        VMSTATE_END_OF_LIST()
    }
};

static void capture_current_time(PT7C4337State *s)
{
    /* Refresh the time registers from the host wall clock. */
    struct tm now;
    qemu_get_timedate(&now, 0);
    s->regs[0] = to_bcd(now.tm_sec);
    s->regs[1] = to_bcd(now.tm_min);
    if (s->regs[2] & HOURS_12) {
        int tmp = now.tm_hour;
        if (tmp % 12 == 0) {
            tmp += 12;
        }
        if (tmp <= 12) {
            s->regs[2] = HOURS_12 | to_bcd(tmp);
        } else {
            s->regs[2] = HOURS_12 | HOURS_PM | to_bcd(tmp - 12);
        }
    } else {
        s->regs[2] = to_bcd(now.tm_hour);
    }
    s->regs[3] = now.tm_wday % 7 + 1;
    s->regs[4] = to_bcd(now.tm_mday);
    s->regs[5] = to_bcd(now.tm_mon + 1);
    if (s->year_workaround) {
        /* ath79 kernel driver: store the full year-1900 value in BCD so
         * its (non-century-aware) parse yields the right year. */
        s->regs[6] = to_bcd(now.tm_year);
    } else {
        /* Normal PT7C4337 / DS1337 behaviour: two-digit BCD year.
         * The Realtek rtc-pt7c4337 driver re-adds 100, so 2026 -> 0x26. */
        s->regs[6] = to_bcd(now.tm_year % 100);
    }
}

static void inc_regptr(PT7C4337State *s)
{
    s->ptr = (s->ptr + 1) & (REG_SIZE - 1);
    if (!s->ptr) {
        capture_current_time(s);
    }
}

static int pt7c4337_event(I2CSlave *i2c, enum i2c_event event)
{
    PT7C4337State *s = PT7C4337(i2c);

    switch (event) {
    case I2C_START_RECV:
        capture_current_time(s);
        break;
    case I2C_START_SEND:
        s->addr_byte = true;
        break;
    default:
        break;
    }

    return 0;
}

static uint8_t pt7c4337_recv(I2CSlave *i2c)
{
    PT7C4337State *s = PT7C4337(i2c);
    uint8_t res = s->regs[s->ptr];

    inc_regptr(s);
    return res;
}

static int pt7c4337_send(I2CSlave *i2c, uint8_t data)
{
    PT7C4337State *s = PT7C4337(i2c);

    if (s->addr_byte) {
        /* First byte after the address is the register pointer. */
        s->ptr = data & (REG_SIZE - 1);
        s->addr_byte = false;
        return 0;
    }

    if (s->ptr == 7) {
        /* Control / status register — keep it so it reads back. */
        s->regs[s->ptr] = data;
    }
    /* Time registers (0-6) and RAM: writes are accepted but ignored,
     * the next read always returns the fresh host wall clock. */
    inc_regptr(s);
    return 0;
}

static void pt7c4337_reset(DeviceState *dev)
{
    PT7C4337State *s = PT7C4337(dev);

    memset(s->regs, 0, REG_SIZE);
    s->ptr = 0;
    s->addr_byte = false;
}

static const Property pt7c4337_properties[] = {
    /* true = ath79 driver workaround (store year-1900 BCD);
     * false = normal two-digit BCD year (Realtek rtc-pt7c4337, real HW). */
    DEFINE_PROP_BOOL("year-workaround", PT7C4337State, year_workaround, false),
};

static void pt7c4337_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = pt7c4337_event;
    k->recv = pt7c4337_recv;
    k->send = pt7c4337_send;
    device_class_set_legacy_reset(dc, pt7c4337_reset);
    dc->vmsd = &vmstate_pt7c4337;
    device_class_set_props(dc, pt7c4337_properties);
}

static const TypeInfo pt7c4337_types[] = {
    {
        .name          = TYPE_PT7C4337,
        .parent        = TYPE_I2C_SLAVE,
        .instance_size = sizeof(PT7C4337State),
        .class_init    = pt7c4337_class_init,
    },
};

DEFINE_TYPES(pt7c4337_types)
