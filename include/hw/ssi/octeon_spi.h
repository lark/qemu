/*
 * Cavium OCTEON SPI controller emulation (cavium,octeon-3010-spi)
 *
 * Controller window at phys 0x0001070000001000.  All registers are 64-bit
 * at 8-byte spacing (Cavium CSR convention):
 *   +0x00 CFG   config / device-check
 *   +0x08 STS   status (loader's wait helper spins while bit0 == 1)
 *   +0x10 LEN   length/trigger: bit16 = transfer enable, bits[12:8] = bytes
 *   +0x80..+0xc8  DAT data port: each 8-byte cell shifts one byte
 *
 * The flash backing is a real m25p80 device on the controller's SSI bus
 * (child bus "ssi"), backed by the flash image file.  DAT accesses are
 * forwarded to it in real time over SSI.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_OCTEON_SPI_H
#define HW_OCTEON_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

/* Register offsets (relative to the controller base) */
#define OCTEON_SPI_CFG      0x00   /* config / device-check */
#define OCTEON_SPI_STS      0x08   /* status: bit0=1 busy */
#define OCTEON_SPI_LEN      0x10   /* length/trigger */
#define OCTEON_SPI_DAT      0x80   /* data port base (each 8B cell = 1 byte) */
#define OCTEON_SPI_DAT_END  0xc8

/* Register-space MMIO size */
#define OCTEON_SPI_MMIO_SIZE 0x1000

/* Fast Read command frame: 0x0B + 3-byte address + 5 dummy cycles.  The
 * probe path writes only opcode + address and the controller clocks the
 * remaining dummy cycles on the LEN trigger.  m25p80 is configured with
 * nonvolatile-cfg=0x0FF3 (3 addr + 5 dummy), so it enters STATE_READ when the
 * 9-byte frame is clocked. */

#define TYPE_OCTEON_SPI "octeon-spi"
OBJECT_DECLARE_SIMPLE_TYPE(OcteonSPIState, OCTEON_SPI)

struct OcteonSPIState {
    SysBusDevice parent_obj;

    /* Register-space MMIO (OCTEON_SPI_MMIO_SIZE) at the controller base.
     * Exposed as sysbus MMIO region 0; the machine maps it at
     * phys 0x1070000001000 (overlapping the bootstatus stub at priority 1). */
    MemoryRegion mmio;

    /* Size of the backing flash in bytes (from the m25p80 device); the
     * internal boot-ROM staging read returns erased 0xFF past this. */
    uint32_t flash_size;

    /* SSI bus to the physical SPI-NOR device (child bus "ssi") */
    SSIBus *ssi;

    /* CS GPIO IRQ output driving the flash chip-select (active-low).
     * The machine connects it to the flash's "ssi-gpio-cs" input. */
    qemu_irq cs_irq;

    /* Register state */
    uint64_t cfg;
    uint64_t sts;

    /* boot-ROM staging.  On device reset, copy `stage_size` bytes from the
     * boot flash into the L2-as-RAM (CAR) window at stage_base[1]
     * (win1 = phys 0x01000000).  0 = disabled.  stage_base[0/2] are unused. */
    uint32_t stage_size;
    hwaddr   stage_base[4];

    /* When nonzero, also stage the stage-1 stub (flash[0..stage_stub_size))
     * into stage_base[3] (win1 base, phys 0x01000000). */
    uint32_t stage_stub_size;

    /* After staging, redirect the boot-device vtable slot[2] (win1+0x4f878)
     * to the RAM descriptor at 0xffffffffc00e0000 (phys 0x010e0000). */
    bool     patch_vtable;

    /* Command/stream state machine */
    bool     cs_asserted;      /* current CS output level (true = asserted) */
    bool     tx_burst;         /* in the DAT write burst of the current command */
    bool     tx_keepcs;        /* previous chunk's TX held CS low (leavecs): the
                                  next DAT burst continues the same write/erase
                                  command and must not re-toggle CS */
    bool     read_stream;      /* command frame complete: DAT reads stream data */
    bool     read_done;        /* data-read ended by a leavecs=0 LEN: the next
                                  DAT write opens a new command, not an RX fill */
    bool     opcode_pending;   /* burst opened with a 0x00 lead: next byte=sopcode */
    uint8_t  opcode;           /* opcode of the command being sent */
    int      cmd_len;          /* bytes forwarded for the current command */
    bool     addr_4byte;       /* flash in 4-byte addressing mode (kernel sent
                                  EN_4BYTE_ADDR 0xB7 on a >16MB part); Fast Read
                                  then carries a 4-byte address (frame 10 vs 9) */

    /* RX-fill capture for data-producing read commands (JEDEC ID 0x9F and
     * Fast Read 0x0B).  The octeon-spi kernel driver sends such a read as:
     * write opcode(+addr) -> LEN trigger -> RX-fill the DAT cells with 0x00 ->
     * trigger -> read the cells back.  Real half-duplex flash answers the data
     * on the very first clocks after the frame, so the 0x00 fill writes consume
     * the bytes; feeding DAT reads straight through to ssi_transfer again would
     * skip/re-clock them (reads all 0x00 -> flash "found" as a tiny 32K part,
     * and any flash data read -- e.g. the squashfs superblock -- returns 0).
     * After a read command's LEN trigger, forward the 0x00 fill writes to
     * m25p80, capture each returned byte per DAT cell, and serve DAT reads
     * from that buffer.  rx_filled distinguishes this 'serve rxbuf'
     * mode from the loader's DriveRead (which reads data via fresh ssi_transfer
     * on DAT reads and never fills, so rx_filled stays false). */
    bool     rx_filled;          /* RX bytes were captured for the current read */
    uint8_t  rxbuf[9];           /* per-DAT-cell captured RX bytes; DAT window
                                    0x80..0xc8 spans 9 cells (idx0..8), so cell 0xc0
                                    (idx8) must not collide onto rxbuf[7] via MIN clamp. */
};

#endif /* HW_OCTEON_SPI_H */
