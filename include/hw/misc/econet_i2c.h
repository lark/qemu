/*
 * EcoNet EN7523 I2C/SIF master register block.
 *
 * The vendor i2c driver (ecnt-i2c) only ioremaps the block and exports its
 * base address; the out-of-tree sif.ko module drives the SIF v2 packet
 * engine directly.  This device implements the register handshake of the
 * SIF v2 engine and turns every decoded burst into a transaction on a
 * regular QEMU I2C bus, so the slaves are real i2c devices (see
 * econet_i2c_slave.h) and an address with no slave behind it is NACKed.
 *
 * Register contract (derived from sif.ko, SIF_V2_X_Write/Read):
 *
 *   CTRL0  (0x40) read-only status: bit 2 (engine idle) and bit 3 (no
 *                 error) always read as one, the other bits are the latch.
 *   CTRL1  (0x44) written to issue a burst:
 *                   bit 4      generate a (repeated) START condition
 *                   bit 5      transmit the bytes latched in DATA0/DATA1
 *                   bit 6      receive the next bytes into DATA0/DATA1
 *                   bits 8..10 burst length minus one (1..8 bytes)
 *                 The first byte of a transmit burst after START is the
 *                 slave address byte, the second is the sub-address and
 *                 the rest is the payload.  A receive burst reads from the
 *                 register pointer the slave kept from the preceding write.
 *                 Read back: bits 16..23 hold one ACK bit per byte of the
 *                 burst just executed, bit 16 being the first byte.  A
 *                 burst that found no slave reads back as all NACK (0).
 *                 There is no separate trigger bit; writing START/TX/RX is
 *                 what starts the burst.
 *   DATA0/DATA1   Transmit latches and receive words, little endian.
 *   STATUS (0x60) bit 0: transaction complete, bit 1: NACK/error.
 *   CLEAR  (0x64) write-1-to-clear for the STATUS bits, reads back as zero.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_ECONET_I2C_H
#define HW_MISC_ECONET_I2C_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define ECONET_I2C_MMIO_SIZE 0x100
#define ECONET_I2C_REG_SIZE  4
#define ECONET_I2C_NUM_REGS  (ECONET_I2C_MMIO_SIZE / ECONET_I2C_REG_SIZE)

#define ECONET_I2C_CTRL0     0x40    /* engine status / configuration */
#define ECONET_I2C_CTRL1     0x44    /* command and ACK status */
#define ECONET_I2C_DATA0     0x50    /* transmit/receive data word 0 */
#define ECONET_I2C_DATA1     0x54    /* transmit/receive data word 1 */
#define ECONET_I2C_STATUS    0x60    /* transaction result, read-only */
#define ECONET_I2C_CLEAR     0x64    /* write-1-to-clear of STATUS */

/* CTRL0 status bits: the engine is always idle and never reports an error. */
#define ECONET_I2C_CTRL0_IDLE   0x00000004
#define ECONET_I2C_CTRL0_NOERR  0x00000008
#define ECONET_I2C_CTRL0_STATUS (ECONET_I2C_CTRL0_IDLE | ECONET_I2C_CTRL0_NOERR)

/* SIF v2 command bits (see the register contract above). */
#define ECONET_I2C_CMD_START     0x00000010
#define ECONET_I2C_CMD_TX        0x00000020
#define ECONET_I2C_CMD_RX        0x00000040
#define ECONET_I2C_CMD_LEN_SHIFT 8
#define ECONET_I2C_CMD_LEN_MASK  0x7
#define ECONET_I2C_BURST_MAX     (ECONET_I2C_CMD_LEN_MASK + 1)

/* CTRL1 bits 1..15 are kept as written, the ACK block is generated. */
#define ECONET_I2C_CTRL1_KEEP_MASK 0x0000fffe
#define ECONET_I2C_ACK_SHIFT       16
#define ECONET_I2C_ACK_BITS        8
#define ECONET_I2C_ACK_MASK        ((1u << ECONET_I2C_ACK_BITS) - 1)

/* STATUS / CLEAR bits. */
#define ECONET_I2C_STATUS_DONE  0x00000001
#define ECONET_I2C_STATUS_NACK  0x00000002
#define ECONET_I2C_STATUS_MASK \
    (ECONET_I2C_STATUS_DONE | ECONET_I2C_STATUS_NACK)

typedef enum EconetI2cPhase {
    ECONET_I2C_PHASE_ADDR = 0,          /* slave address byte */
    ECONET_I2C_PHASE_SUBADDR,           /* sub-address byte */
    ECONET_I2C_PHASE_DATA,              /* write payload */
    ECONET_I2C_PHASE_READ,              /* read transaction, payload ignored */
} EconetI2cPhase;

#define TYPE_ECONET_I2C "econet-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(EconetI2cState, ECONET_I2C)

struct EconetI2cState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    I2CBus *bus;
    uint32_t regs[ECONET_I2C_NUM_REGS];

    /* Device visible transaction result, cleared through CLEAR. */
    uint32_t status;
    /* One ACK bit per byte of the burst just executed (CTRL1 bits 16..23). */
    uint32_t ack_bits;

    /* Whether a transfer is currently open on the i2c bus. */
    bool xfer;

    /*
     * Per transaction state machine, reset by a START condition.  It is
     * migrated along with the write payload replay buffer below, so a
     * transaction that was opened but not finished survives migration.
     */
    uint8_t cur_addr;                   /* slave being addressed */
    uint16_t cur_subaddr;
    uint8_t phase;                      /* EconetI2cPhase */

    /*
     * Payload bytes written since the sub-address.  The destination slave
     * pointer is advanced by i2c_send(), so the bytes are replayed after
     * migration to put the slave back where it was.  A write longer than one
     * burst is not resumable; wr_lost records that so the migrated
     * transaction is dropped instead of being resumed at the wrong offset.
     */
    uint8_t wr_len;
    bool wr_lost;
    uint8_t wr_bytes[ECONET_I2C_BURST_MAX];

    uint32_t rd_data0;
    uint32_t rd_data1;
};

#endif /* HW_MISC_ECONET_I2C_H */
