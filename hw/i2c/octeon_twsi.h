/*
 * QEMU Cavium Octeon TWSI controller model.
 *
 * The board handle carries the synthesized SPD eeprom and the RAM geometry.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_I2C_OCTEON_TWSI_H
#define HW_I2C_OCTEON_TWSI_H

#include "system/memory.h"

typedef struct OcteonTwsiBoard OcteonTwsiBoard;

#define OCTEON_TWSI_COUNT   2
#define OCTEON_TWSI0_BASE   0x1180000001000ULL
#define OCTEON_TWSI1_BASE   0x1180000001200ULL

/*
 * Allocate the board handle (owns the SPD eeprom state).  @ram_size is used
 * to synthesize the DDR SPD geometry.
 */
OcteonTwsiBoard *octeon_twsi_board_new(uint64_t ram_size);

/*
 * Realize the two TWSI controllers + SPD eeprom and map each TWSI controller
 * under @container at its fixed MIO base at priority 1 (above the board's MIO
 * stub), so the controllers have their own IO window and never fall through to
 * a catch-all.  @container is the (container) MemoryRegion that covers the MIO
 * window; pass NULL to mount on system memory instead.
 */
void octeon_init_twsi(OcteonTwsiBoard *b, MemoryRegion *container);

#endif /* HW_I2C_OCTEON_TWSI_H */