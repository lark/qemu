/*
 * EcoNet EN7523 I2C/SIF master register block.
 *
 * See include/hw/misc/econet_i2c.h.  Bursts written to CTRL1 are decoded
 * into ordinary QEMU i2c transactions: the address byte selects a slave on
 * the bus, following transmit bytes are written to it and receive bursts
 * read from it.  An address without a slave behind it is NACKed, which is
 * reported through the ACK block and STATUS.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/misc/econet_i2c.h"

/* Value presented for a receive burst with no slave behind the address. */
#define ECONET_I2C_NO_DATA 0xffffffffu

/* Number of bytes described by the burst length field of @ctrl. */
static unsigned econet_i2c_burst_len(uint32_t ctrl)
{
    return ((ctrl >> ECONET_I2C_CMD_LEN_SHIFT) & ECONET_I2C_CMD_LEN_MASK) + 1;
}

/* Return the burst byte i of the latched transmit words. */
static uint8_t econet_i2c_burst_byte(EconetI2cState *s, unsigned i)
{
    uint32_t word = i < ECONET_I2C_REG_SIZE
                    ? s->regs[ECONET_I2C_DATA0 / ECONET_I2C_REG_SIZE]
                    : s->regs[ECONET_I2C_DATA1 / ECONET_I2C_REG_SIZE];

    return extract32(word, (i % ECONET_I2C_REG_SIZE) * 8, 8);
}

static void econet_i2c_end_transfer(EconetI2cState *s)
{
    if (s->xfer) {
        i2c_end_transfer(s->bus);
        s->xfer = false;
    }
}

/* Start a transfer to @addr, returning true when the slave ACKed. */
static bool econet_i2c_start(EconetI2cState *s, uint8_t addr, bool is_recv)
{
    econet_i2c_end_transfer(s);

    if (i2c_start_transfer(s->bus, addr, is_recv) != 0) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: no slave at address 0x%02x (NACK)\n",
                      __func__, addr);
        return false;
    }

    s->xfer = true;
    return true;
}

/*
 * Feed the bytes of one transmit burst into the bus.
 *
 * The first byte after START is the slave address; when it carries the
 * read bit the transfer is switched to receive mode and the remaining
 * bytes of the burst are not sent to the slave.
 */
static void econet_i2c_tx_burst(EconetI2cState *s, uint32_t ctrl)
{
    unsigned n = econet_i2c_burst_len(ctrl);
    unsigned ack = 0;
    bool nack = false;
    unsigned i;

    if (s->phase == ECONET_I2C_PHASE_ADDR) {
        uint8_t byte = econet_i2c_burst_byte(s, 0);
        bool is_recv = byte & 1;

        s->cur_addr = byte >> 1;
        if (econet_i2c_start(s, s->cur_addr, is_recv)) {
            ack |= 1;
        } else {
            nack = true;
        }
        s->phase = is_recv ? ECONET_I2C_PHASE_READ : ECONET_I2C_PHASE_SUBADDR;
        s->wr_len = 0;
        s->wr_lost = false;
        i = 1;
    } else {
        i = 0;
    }

    for (; i < n; i++) {
        uint8_t byte = econet_i2c_burst_byte(s, i);

        if (s->phase == ECONET_I2C_PHASE_READ) {
            /* Payload of a read transaction: never written to the slave. */
            continue;
        }
        if (!s->xfer) {
            /* No slave was selected: the burst cannot be acknowledged. */
            nack = true;
            continue;
        }
        if (i2c_send(s->bus, byte) != 0) {
            nack = true;
            continue;
        }
        ack |= 1u << i;
        if (s->phase == ECONET_I2C_PHASE_SUBADDR) {
            s->cur_subaddr = byte;
            s->phase = ECONET_I2C_PHASE_DATA;
            s->wr_len = 0;
        } else if (s->wr_len < ARRAY_SIZE(s->wr_bytes)) {
            /*
             * Remember the payload so that a migration in the middle of the
             * transaction can replay it and restore the slave pointer.
             */
            s->wr_bytes[s->wr_len++] = byte;
        } else {
            /* Too long to replay: the transaction is not migratable. */
            s->wr_lost = true;
        }
    }

    s->ack_bits = ack;
    s->status = ECONET_I2C_STATUS_DONE |
                (nack ? ECONET_I2C_STATUS_NACK : 0);
}

/* Read one burst from the current slave. */
static void econet_i2c_rx_burst(EconetI2cState *s, uint32_t ctrl)
{
    unsigned n = econet_i2c_burst_len(ctrl);
    unsigned i;

    s->rd_data0 = 0;
    s->rd_data1 = 0;

    if (!s->xfer) {
        /* Nobody answered the address: NACK and all-ones payload. */
        s->rd_data0 = ECONET_I2C_NO_DATA;
        s->rd_data1 = ECONET_I2C_NO_DATA;
        s->ack_bits = 0;
        s->status = ECONET_I2C_STATUS_DONE | ECONET_I2C_STATUS_NACK;
        return;
    }

    for (i = 0; i < n; i++) {
        uint32_t byte = i2c_recv(s->bus);

        if (i < ECONET_I2C_REG_SIZE) {
            s->rd_data0 |= byte << (i * 8);
        } else {
            s->rd_data1 |= byte << ((i - ECONET_I2C_REG_SIZE) * 8);
        }
    }

    /* A receive burst completes the transaction. */
    econet_i2c_end_transfer(s);
    s->phase = ECONET_I2C_PHASE_DATA;

    s->ack_bits = (1u << n) - 1;
    s->status = ECONET_I2C_STATUS_DONE;
}

static uint64_t econet_i2c_read(void *opaque, hwaddr offset, unsigned size)
{
    EconetI2cState *s = ECONET_I2C(opaque);
    uint32_t index = offset / ECONET_I2C_REG_SIZE;

    if (offset >= ECONET_I2C_MMIO_SIZE ||
        (offset & (ECONET_I2C_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    switch (offset) {
    case ECONET_I2C_CTRL0:
        /* Idle engine with no error pending. */
        return (s->regs[index] & ~ECONET_I2C_CTRL0_STATUS) |
               ECONET_I2C_CTRL0_STATUS;
    case ECONET_I2C_CTRL1:
        /* Report the ACK bits of the burst that was issued last. */
        return (s->regs[index] & ECONET_I2C_CTRL1_KEEP_MASK) |
               ((s->ack_bits & ECONET_I2C_ACK_MASK) << ECONET_I2C_ACK_SHIFT);
    case ECONET_I2C_STATUS:
        return s->status;
    case ECONET_I2C_DATA0:
        return s->rd_data0;
    case ECONET_I2C_DATA1:
        return s->rd_data1;
    default:
        return s->regs[index];
    }
}

static void econet_i2c_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    EconetI2cState *s = ECONET_I2C(opaque);
    uint32_t index = offset / ECONET_I2C_REG_SIZE;

    if (offset >= ECONET_I2C_MMIO_SIZE ||
        (offset & (ECONET_I2C_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    switch (offset) {
    case ECONET_I2C_STATUS:
        /*
         * The completion/error bits are sticky.  CLEAR is the documented way
         * to drop them, but drivers also write STATUS itself before starting
         * a transaction, so treat any write as a clear.
         */
        s->status = 0;
        return;
    case ECONET_I2C_CLEAR:
        s->status &= ~(value & ECONET_I2C_STATUS_MASK);
        s->regs[index] = 0;
        return;
    default:
        break;
    }

    s->regs[index] = value;

    if (offset != ECONET_I2C_CTRL1) {
        return;
    }

    /* A START condition always begins a fresh transaction. */
    if (value & ECONET_I2C_CMD_START) {
        econet_i2c_end_transfer(s);
        s->phase = ECONET_I2C_PHASE_ADDR;
        s->cur_subaddr = 0;
        s->status = 0;
        s->ack_bits = 0;
    }

    if (value & ECONET_I2C_CMD_TX) {
        econet_i2c_tx_burst(s, value);
    } else if (value & ECONET_I2C_CMD_RX) {
        econet_i2c_rx_burst(s, value);
    }
}

static const MemoryRegionOps econet_i2c_ops = {
    .read = econet_i2c_read,
    .write = econet_i2c_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void econet_i2c_reset(DeviceState *dev)
{
    EconetI2cState *s = ECONET_I2C(dev);

    econet_i2c_end_transfer(s);
    memset(s->regs, 0, sizeof(s->regs));
    s->status = 0;
    s->ack_bits = 0;
    s->cur_addr = 0;
    s->cur_subaddr = 0;
    s->phase = ECONET_I2C_PHASE_ADDR;
    s->wr_len = 0;
    s->wr_lost = false;
    s->rd_data0 = ECONET_I2C_NO_DATA;
    s->rd_data1 = ECONET_I2C_NO_DATA;
}

static void econet_i2c_realize(DeviceState *dev, Error **errp)
{
    EconetI2cState *s = ECONET_I2C(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    s->bus = i2c_init_bus(dev, "i2c");
    s->rd_data0 = ECONET_I2C_NO_DATA;
    s->rd_data1 = ECONET_I2C_NO_DATA;

    memory_region_init_io(&s->mmio, OBJECT(dev), &econet_i2c_ops, s,
                          TYPE_ECONET_I2C, ECONET_I2C_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
}

static void econet_i2c_unrealize(DeviceState *dev)
{
    econet_i2c_end_transfer(ECONET_I2C(dev));
}

/*
 * Rebuild the in-flight transaction on the destination bus.  The slaves
 * migrate their own register files, so the master only has to reopen the
 * transfer and, for a write in progress, replay the bytes the slave has
 * already accepted: a fresh START puts the slave back into its pointer
 * phase, and the replay leaves it at exactly the register it was about to
 * write.
 */
static int econet_i2c_post_load(void *opaque, int version_id)
{
    EconetI2cState *s = opaque;
    bool open = s->xfer;
    unsigned i;

    s->xfer = false;
    if (!open || !s->bus) {
        return 0;
    }
    if (s->wr_lost) {
        /*
         * The payload was longer than the replay buffer, so the slave
         * pointer cannot be put back.  Leave the transfer closed: the next
         * burst is NACKed and the guest retries the whole transaction.
         */
        return 0;
    }

    if (i2c_start_transfer(s->bus, s->cur_addr,
                           s->phase == ECONET_I2C_PHASE_READ) != 0) {
        /* The address is unpopulated on this bus; the next burst re-probes. */
        return 0;
    }
    s->xfer = true;

    if (s->phase == ECONET_I2C_PHASE_DATA) {
        i2c_send(s->bus, s->cur_subaddr & 0xff);
        for (i = 0; i < s->wr_len; i++) {
            i2c_send(s->bus, s->wr_bytes[i]);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_econet_i2c = {
    .name = TYPE_ECONET_I2C,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = econet_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, EconetI2cState, ECONET_I2C_NUM_REGS),
        VMSTATE_UINT32(status, EconetI2cState),
        VMSTATE_UINT32(ack_bits, EconetI2cState),
        VMSTATE_UINT32(rd_data0, EconetI2cState),
        VMSTATE_UINT32(rd_data1, EconetI2cState),
        VMSTATE_BOOL_V(xfer, EconetI2cState, 2),
        VMSTATE_UINT8_V(cur_addr, EconetI2cState, 2),
        VMSTATE_UINT16_V(cur_subaddr, EconetI2cState, 2),
        VMSTATE_UINT8_V(phase, EconetI2cState, 2),
        VMSTATE_UINT8_V(wr_len, EconetI2cState, 2),
        VMSTATE_BOOL_V(wr_lost, EconetI2cState, 2),
        VMSTATE_UINT8_ARRAY_V(wr_bytes, EconetI2cState,
                              ECONET_I2C_BURST_MAX, 2),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = econet_i2c_realize;
    dc->unrealize = econet_i2c_unrealize;
    device_class_set_legacy_reset(dc, econet_i2c_reset);
    dc->vmsd = &vmstate_econet_i2c;
    /* The register block is board specific. */
    dc->user_creatable = false;
    dc->desc = "EcoNet EN7523 I2C/SIF master (SIF v2, i2c bus master)";
}

static const TypeInfo econet_i2c_info = {
    .name          = TYPE_ECONET_I2C,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(EconetI2cState),
    .class_init    = econet_i2c_class_init,
};

static void econet_i2c_register_types(void)
{
    type_register_static(&econet_i2c_info);
}

type_init(econet_i2c_register_types)
