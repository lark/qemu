/*
 * Cavium OCTEON SPI controller emulation (cavium,octeon-3010-spi)
 *
 * Window at phys 0x0001070000001000: CFG (+0x00), STS (+0x08) whose bit0 reads
 * 0 once a transfer completed, LEN (+0x10) with bit16 as the transfer trigger,
 * and the DAT cells (+0x80..+0xc8) that shift one flash byte each.  DAT is
 * forwarded to a real m25p80 on the SSI bus; the LEN `leavecs` bit controls CS
 * so multi-chunk page programs stay in one command.  m25p80 runs in 3-byte
 * address mode with nonvolatile-cfg=0x5FFF, matching the 9-byte Fast Read
 * frame the Stage 1.5 loader sends.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/octeon_spi.h"
#include "hw/ssi/ssi.h"
#include "hw/arbator/arbator-boot.h"
#include "migration/vmstate.h"



/* The loader's Fast Read command frame is 9 bytes: opcode + 8 bytes that
 * m25p80 (3-byte addressing, nonvolatile-cfg=0x5FFF => 3 addr + 5 dummy)
 * collects before it enters STATE_READ and streams the data bytes. */
#define OCTEON_SPI_FRAME_LEN    9   /* opcode + 3-byte address + 5 dummy */










/* =====================================================================
 * Internal flash read (used ONLY by the boot-ROM staging below).
 *
 * Octeon does NOT support SPI-flash XIP: the on-chip mask BootROM (not
 * modelled here) reads the boot SPI NOR through this controller and copies
 * flash[0..SIZE) into the L2-as-RAM window before jumping to it.  The
 * staging code needs those same flash bytes, so it reads them directly
 * over the controller's SSI bus (assert CS, Fast Read frame, clock the
 * data back) -- no memory-mapped flash window exists anywhere in the map.
 * The m25p80 child has already been held when the controller's reset
 * handler runs, so these reads return the real flash image bytes.
 * ===================================================================== */
#define OCT_NOR_READ       0x0b  /* FAST_READ (same frame the loader uses) */
#define OCT_NOR_READ_DUMMY 5     /* nonvolatile-cfg=0x0FF3 => 3 addr + 5 dummy */











