/*
 * EcoNet I2C slave with a byte addressed register file.
 *
 * The TL-R5408PB-AC has two RTL8239H-class PSE controllers and their host
 * bridge on the SIF bus.  The vendor PoE daemon talks to them through a
 * simple register protocol: the first byte after the address is a register
 * pointer and every following byte reads or writes the register file in
 * sequence.  This device implements exactly that, with the identification
 * and status values the vendor daemon probes for.
 *
 * The register file is 64 KiB so the host boot image, which is streamed as
 * one long sequential write, does not wrap onto the control registers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_ECONET_I2C_SLAVE_H
#define HW_MISC_ECONET_I2C_SLAVE_H

#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define ECONET_I2C_SLAVE_SPACE 0x10000

#define TYPE_ECONET_I2C_SLAVE "econet-i2c-slave"
OBJECT_DECLARE_SIMPLE_TYPE(EconetI2cSlaveState, ECONET_I2C_SLAVE)

struct EconetI2cSlaveState {
    I2CSlave parent_obj;

    uint8_t mem[ECONET_I2C_SLAVE_SPACE];
    uint16_t ptr;
    /* The next byte received is the register pointer, not data. */
    bool next_is_ptr;
};

#endif /* HW_MISC_ECONET_I2C_SLAVE_H */
