/*
 * OCTEON catch-all MMIO, IPD clock, DFM counter and high-speed UART.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "system/memory.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"


/*
 * Catch-all MMIO: lowest-priority region over the whole physical address
 * space.  Reads return ~0 (unmapped hardware) and writes are absorbed.
 */
/* OCTEON-II memory-interface BIST status: the loader ANDs each with ~0 and
 * expects 0 (pass).  DRAM size comes from OCT_MIO_CHIP_ID, not from here. */
#define OCT_PROBE_ID_LMC0_LOW  0x1070000100078ULL   /* CVMX_MIXX_BIST(0) */
#define OCT_PROBE_ID_LMC0_HIGH 0x1070000100878ULL   /* CVMX_MIXX_BIST(1) */
#define OCT_PROBE_ID_DFM       0x1df0000000000ULL   /* CVMX_DPI_BIST_STATUS */
#define OCT_PROBE_ID_BOOTFREQ  0x11f0000010580ULL   /* CVMX_PEXP_SLI_BIST_STATUS */

/* Guest freebuf refill counter: a read > 0 means "refill that many pool0
 * buffers".  Synthesized from the real pool0 depth (octeon-eth) so the driver
 * replenishes exactly the deficit; an all-ones read would starve pool0. */
#define OCT_RX_REFILL_CNT_PA  0x1f000000007fcULL

static bool oct_catchall_identity(hwaddr pa)
{
    return pa == OCT_PROBE_ID_LMC0_LOW || pa == OCT_PROBE_ID_LMC0_HIGH ||
           pa == OCT_PROBE_ID_DFM || pa == OCT_PROBE_ID_BOOTFREQ;
}

static uint64_t oct_catchall_read(void *opaque, hwaddr pa, unsigned size)
{
    if (pa == OCT_RX_REFILL_CNT_PA) {
        /* See OCT_RX_REFILL_CNT_PA (octeon-eth pool0 depth). */
        return octeon_eth_rx_refill_cnt(octeon_soc.eth);
    }
    if (oct_catchall_identity(pa)) {
        return 0;   /* BIST status: 0 = passed (firmware expects zero) */
    }
    /* Unmodelled reads return all-ones as real hardware does; a 0 would be
     * taken as "valid but zero" and derive garbage pointers/clocks. */
    return ~(uint64_t)0;
}

static void oct_catchall_write(void *opaque, hwaddr pa, uint64_t val,
                              unsigned size)
{
}

const MemoryRegionOps oct_catchall_ops = {
    .read = oct_catchall_read,
    .write = oct_catchall_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};
/* IPD: only CLK_COUNT (offset 0x338) is modelled, as a free-running counter of
 * OCTEON_IO_HZ ticks.  octeon_init_cvmcount() reads it to calibrate __udelay;
 * a constant 0 never converges. */
#define OCTEON_IPD_CLK_COUNT 0x338

static uint64_t octeon_ipd_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t val = 0;
    hwaddr reg = addr & ~7ULL;
    if (reg == OCTEON_IPD_CLK_COUNT) {
        uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        val = muldiv64(now, OCTEON_IO_HZ, NANOSECONDS_PER_SECOND);
    }
    return val;
}

static void octeon_ipd_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
}

const MemoryRegionOps octeon_ipd_ops = {
    .read = octeon_ipd_read,
    .write = octeon_ipd_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 8,
    /* An explicit .impl is required: the default impl.max_access_size of 4
     * splits a guest 64-bit ld into two 32-bit reads returning different live
     * values, which corrupts the CvmCount calibration. */
    .impl.min_access_size = 4,
    .impl.max_access_size = 8,
};

/* DFM clock counter at phys 0xfff26b00: the loader derives the DFM MHz from
 * it, so it must be free-running; a 0 breaks the clock calibration. */
static uint64_t oct_dfm_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t v = muldiv64(now, OCTEON_IO_HZ, NANOSECONDS_PER_SECOND);
    return v & 0xffffffffULL;   /* 32-bit free-running counter */
}

static void oct_dfm_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
}

const MemoryRegionOps oct_dfm_ops = {
    .read  = oct_dfm_read,
    .write = oct_dfm_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 8,
    .impl.min_access_size = 4,
    .impl.max_access_size = 8,
};

static uint64_t octeon_uart_htx_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void octeon_uart_htx_write(void *opaque, hwaddr addr,
                                  uint64_t value, unsigned size)
{
    OcteonUartHtx *h = opaque;
    uint8_t c = value & 0xff;

    qemu_chr_write_all(h->chr, &c, 1);
}

const MemoryRegionOps octeon_uart_htx_ops = {
    .read = octeon_uart_htx_read,
    .write = octeon_uart_htx_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.max_access_size = 8,
    .impl.max_access_size = 8,
};
