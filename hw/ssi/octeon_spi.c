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

/* Single instance on the Arbator machine is remembered so the CFE firmware's
 * warm "reset" (guest branch to the low-window vector, phys 0x0) can re-stage
 * the loader without a real device-reset (see octeon_spi_bootrom_warm_reset). */
static OcteonSPIState *g_oct_spi;

/* The boot loader (stage-1.5) image lives at flash[OCTEON_LOADER_FLASH_OFF..]
 * in the SPI NOR (verified: the runtime win1 content matches flash[0x10000+off]
 * for off < 0x4aff4, and win1[0] is the loader's `beqz $0,c0000500` entry that
 * skips its image header and self-bootstraps).  The mask BootROM stages this
 * region into the L2-as-RAM (CAR) window; it does NOT copy flash[0..]. */
#define OCTEON_LOADER_FLASH_OFF 0x10000u

/* The loader's Fast Read command frame is 9 bytes: opcode + 8 bytes that
 * m25p80 (3-byte addressing, nonvolatile-cfg=0x5FFF => 3 addr + 5 dummy)
 * collects before it enters STATE_READ and streams the data bytes. */
#define OCTEON_SPI_FRAME_LEN    9   /* opcode + 3-byte address + 5 dummy */

/* The boot stage-1 stub lives at flash[0..OCTEON_STUB_FLASH_SIZE) and is
 * linked at 0xffffffffc1000000.  physaddr resolves both c0 and c1 kseg2
 * windows to win1 base (phys 0x01000000), so the stub/c100 is an alias of
 * the loader/c000 window -- the same win1 where stage-1.5 also lands.  Its
 * real code/data span 0x0..0x1d87 plus the 0x1d90.. ref-clock / global
 * table; stage a round 8KB so the whole stub + its data + the 0xa0 memcpy
 * template (that main-init copies to the win1+0x4e500 trampoline) land in
 * win1 at their link addresses. */
#define OCTEON_STUB_FLASH_OFF   0x00000u
#define OCTEON_STUB_FLASH_SIZE  0x2000u


static void octeon_spi_set_cs(OcteonSPIState *s, bool asserted)
{
    if (asserted == s->cs_asserted) {
        return;
    }
    s->cs_asserted = asserted;
    if (asserted) {
        qemu_irq_lower(s->cs_irq);
    } else {
        qemu_irq_raise(s->cs_irq);
    }
}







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

static uint64_t octeon_spi_flash_read(OcteonSPIState *s, hwaddr addr,
                                      unsigned size)
{
    uint64_t data = 0;
    unsigned i;

    if (addr >= s->flash_size) {
        /* Past the real part: return erased 0xFF instead of faulting. */
        return (size == 4) ? 0xFFFFFFFFULL :
               (size == 2) ? 0xFFFFULL : 0xFFULL;
    }

    octeon_spi_set_cs(s, true);
    ssi_transfer(s->ssi, OCT_NOR_READ);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (i = 0; i < OCT_NOR_READ_DUMMY; i++) {
        ssi_transfer(s->ssi, 0x00);
    }
    for (i = 0; i < size; i++) {
        /* big-endian guest: the byte at the lowest address is the MSB */
        data |= (uint64_t)ssi_transfer(s->ssi, 0x00) << (8 * (size - 1 - i));
    }
    octeon_spi_set_cs(s, false);
    return data;
}

/* Copy `size` bytes of the boot flash at `flash_off` into the physical
 * window `dst` (SSI -> m25p80).  Mirrors the mask BootROM's stage-1 SPI read
 * of the boot NOR (Octeon has no SPI-flash XIP). */
static void octeon_spi_stage_copy(OcteonSPIState *s, hwaddr flash_off,
                                  hwaddr dst, uint32_t size)
{
    uint8_t buf[0x1000];
    uint32_t off = 0;

    while (off < size) {
        unsigned n = MIN(size - off, sizeof(buf));
        unsigned i;
        for (i = 0; i < (n & ~3u); i += 4) {
            uint64_t val = octeon_spi_flash_read(s, flash_off + off + i, 4);
            buf[i + 0] = (val >> 24) & 0xff;
            buf[i + 1] = (val >> 16) & 0xff;
            buf[i + 2] = (val >> 8) & 0xff;
            buf[i + 3] = (val >> 0) & 0xff;
        }
        for (; i < n; i++) {
            buf[i] = octeon_spi_flash_read(s, flash_off + off + i, 1) & 0xff;
        }
        arbator_boot_write(dst + off, buf, n);
        off += n;
    }
}

/*
 * boot-ROM staging.  Runs from THIS device's reset handler, which the
 * resettable machinery drives AFTER the child m25p80 has already been held,
 * so every read below fetches correctly-configured flash bytes through the
 * internal octeon_spi_flash_read() (SSI -> m25p80).  Copies `stage_size`
 * bytes of the boot flash into the on-chip windows, mirroring the mask
 * BootROM (which on real Octeon reads flash via SPI -- there is no XIP).
 */
static void octeon_spi_bootrom_stage(OcteonSPIState *s)
{
    if (!s->stage_size && !s->stage_stub_size) {
        return;
    }

    /* Stage the boot stage-1 stub (flash[0..0x2000]) into win1 base
     * (stage_base[3] is configured = OCTEON_L2CCAR_BASE = phys 0x01000000, the
     * window that the c100 kseg2 alias resolves to, same as c000 for the
     * loader).  When the machine configured stage-stub-size + stage-base-3. */
    if (s->stage_stub_size) {
        octeon_spi_stage_copy(s, OCTEON_STUB_FLASH_OFF, s->stage_base[3],
                              s->stage_stub_size);
        info_report("Octeon: boot-ROM staged %u-byte stage-1 stub into "
                    "c100/win1 base (phys 0x%lx)",
                    s->stage_stub_size, (unsigned long)s->stage_base[3]);
    }

    /* Optionally pre-stage the stage-1.5 loader (flash[OCTEON_LOADER_FLASH_OFF..])
     * into the L2-as-RAM (CAR) window (stage_base[1] = win1, phys 0x01000000).
     * This is NOT the normal path: on real Octeon the boot stub loads stage-1.5
     * itself (verified here -- the stub's SPI flash scan runs over the modelled
     * 0x107 window and hands off to the loader).  When stage-loader-size is set
     * the model pre-copies it, but leaving it 0 lets the stub perform the copy
     * (avoids the overlapping re-copy that clobbered win1's trampoline region). */
    if (s->stage_size) {
        octeon_spi_stage_copy(s, OCTEON_LOADER_FLASH_OFF, s->stage_base[1],
                              s->stage_size);
        /*
         * Option 1: RAM-side device-table injection (2026-09-01): after
         * pre-staging the loader into win1 (0x01000000), redirect the
         * boot-device vtable slot[2] (phys 0x0104f878) to the valid
         * descriptor+stub written into RAM at 0x010e0000 by
         * arbator_octeon_init.  Patching win1 RAM -- not flash -- keeps the
         * ROM's flash-blob CRC check happy, so the loader's dispatch
         * (`lw t9,36(v0)`) retires a real stub instead of jr t9(0).
         */
        if (s->patch_vtable &&
            (s->stage_base[1] & 0xffffff) == 0 && s->stage_size > 0x4f880) {
            static const uint8_t slot_patch[4] = { 0xc0, 0x0e, 0x00, 0x00 };
            arbator_boot_write(s->stage_base[1] + 0x4f878,
                               slot_patch, sizeof(slot_patch));
            info_report("Octeon: vtable slot[2] redirected to RAM descriptor "
                        "0xffffffffc00e0000 (phys 0x010e0000)");
        }
        info_report("Octeon: boot-ROM staged %u bytes into L2C CAR window "
                    "(phys 0x%lx)", s->stage_size,
                    (unsigned long)s->stage_base[1]);
    }
}

/* Warm-reset re-stage.  The CFE "reset" re-enters the low-window vector
 * (phys 0x0) with a plain guest branch; QEMU never drives the SPI device's
 * reset handler there, so win1 keeps the runtime strings that stage-1.5 wrote
 * over offset 0x1484 -- making the stub's `jal 0x1001484` hit data.  On the
 * guest's re-entry to the low window we re-stage like the hardware boot-ROM,
 * restoring win1[0x1484] to the loader code so the warm-reset can proceed. */
void octeon_spi_bootrom_warm_reset(void)
{
    if (g_oct_spi) {
        octeon_spi_bootrom_stage(g_oct_spi);
    }
}







