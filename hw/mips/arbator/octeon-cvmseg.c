/*
 * OCTEON CVMSEG per-core scratch and the ioBDMA ordered-IO port.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/cpus.h"
#include "system/memory.h"
#include "system/physmem.h"
#include "system/system.h"
#include "target/mips/cpu.h"
#include "target/mips/cpu-qom.h"
#include "hw/arbator/arbator-boot.h"
#include "hw/arbator/arbator-urm.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"


/*
 * POW get-work over ioBDMA: the guest SENDSINGLEs a cvmx_pow_iobdma_store_t
 * (did = CVMX_OCT_DID_TAG_SWTAG) to the ordered-IO port, then reads the named
 * scratch slot back with CVMX_SYNCIOBDMA.  QEMU has no POW queue, so the
 * modelled response is "no work" (bit0 set); a slot reading 0 would be taken
 * as a valid WQE pointer and dereferenced, so the port deposits it itself.
 */

#define OCT_POW_DID_SWTAG   0x60                   /* CVMX_OCT_DID_TAG_SWTAG */

/*
 * CVMSEG: per-core 384-byte scratch at CVMX_SCRATCH_BASE: block 0 = POW
 * get-work result, block 1 = TLS / thread pointer (0xffffffffffff80f8),
 * block 2 = LMTDMA scratch.  The guest reloads the TLS cell into k0 on every
 * eret and rewrites it on context switch, so the backing is indexed by
 * cpu_index: a shared cell would let another core's TP=0 clobber it.
 */

/* The core whose CVMSEG an access targets: scratch MMIO is shared, so
 * current_cpu picks it; fall back to core 0 when no CPU context is live. */
static unsigned oct_cvmseg_core(void)
{
    int core = 0;
    if (current_cpu) {
        core = CPU(current_cpu)->cpu_index;
    }
    if (core < 0 || core >= OCTEON_MAX_CORES) {
        core = 0;
    }
    return (unsigned)core;
}

/* off == 0 folds an all-zero slot back to no_work; a raw 0 would be decoded as
 * a WQE pointer. */
static uint64_t oct_cvmseg_read(void *opaque, hwaddr off, unsigned size)
{
    unsigned core = oct_cvmseg_core();
    const uint8_t *b = octeon_soc.cvmseg[core];
    uint64_t r = 0;

    if (off == 0) {
        uint64_t v = 0;
        for (unsigned i = 0; i < 8; i++) {
            v = (v << 8) | b[i];
        }
        if (v == 0x0000000000000000ULL) {
            v = 0x8000000000000001ULL;   /* no_work */
        }
        r = v >> (56 - 8 * (off + size - 1));
        if (size < 8) {
            r &= (1ULL << (8 * size)) - 1;
        }
    } else {
        for (unsigned i = 0; i < size; i++) {
            r = (r << 8) | b[off + i];
        }
    }
    return r;
}

static void oct_cvmseg_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    unsigned core = oct_cvmseg_core();
    uint8_t *b = octeon_soc.cvmseg[core];
    /* TLS cell (block1 0xf8-0xff): overlay the written lanes; the cell tracks
     * the last write verbatim, including resume()'s 0-clobber. */
    if ((off < 0x100) && (off + size > 0xf8)) {
        if (size > 8) { size = 8; } /* defensive; impl caps at 8 anyway */
        uint64_t old = octeon_soc.cvmseg_tls[core];
        uint64_t neu = old;
        for (unsigned i = 0; i < size; i++) {
            unsigned lane = off + i;
            if (lane < 0xf8 || lane >= 0x100) { continue; }
            unsigned sh = 56 - 8 * (lane - 0xf8);
            unsigned bshift = 8 * (size - 1 - i);
            neu &= ~(0xffULL << sh);
            neu |= ((uint64_t)((val >> bshift) & 0xff)) << sh;
        }
        octeon_soc.cvmseg_tls[core] = neu;
    }
    for (unsigned i = 0; i < size; i++) {
        b[off + i] = (val >> (8 * (size - 1 - i))) & 0xff;
    }
}

const MemoryRegionOps oct_cvmseg_ops = {
    .read = oct_cvmseg_read,
    .write = oct_cvmseg_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* Ordered-IO port: SENDSINGLE store; decodes as cvmx_pow_iobdma_store_t. */
static void oct_iobdma_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    unsigned scraddr = (val >> 56) & 0xff;   /* scratch word index */
    unsigned len     = (val >> 48) & 0xff;   /* word count in response */
    unsigned did     = (val >> 40) & 0xff;   /* device id */
    if (len == 0 || did != OCT_POW_DID_SWTAG) {
        return;
    }
    hwaddr saddr = (hwaddr)scraddr * 8;
    if (saddr + 8 > OCT_CVMSEG_SIZE) { return; }
    /* no_work response (cvmx_pow_tag_load_resp_t): bit63 MUST be set because
     * the kernel decodes it as `bltz`; bit0 serves the async decoder path. */
    uint64_t resp = 0x8000000000000001ULL;
    /* Deposit big-endian into the current core's slot (the region is
     * DEVICE_BIG_ENDIAN); a host-order store would clear bit63 and be
     * mis-decoded as a WQE pointer. */
    uint8_t *b = octeon_soc.cvmseg[oct_cvmseg_core()];
    for (int i = 0; i < 8; i++) {
        b[saddr + i] = (resp >> (56 - 8 * i)) & 0xff;
    }
}

static uint64_t oct_iobdma_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

const MemoryRegionOps oct_iobdma_ops = {
    .read = oct_iobdma_read,
    .write = oct_iobdma_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 8,
    .impl.max_access_size = 8,
};
