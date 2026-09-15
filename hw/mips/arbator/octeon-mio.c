/*
 * OCTEON MIO CSR block: clock/DDR/L2C/boot-bus registers.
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


/* CVMX_MIO_QLMX_CFG(n) in the MIO window (0x1590 + 8*n): the kernel reads
 * QLM2_CFG for iface0 and QLM0_CFG for iface1, not GMX_INF_MODE. */
#define OCT_MIO_QLMX_CFG0  0x1590ULL
#define OCT_MIO_QLMX_CFG2  0x15a0ULL

/* Modelled MIO CSR defaults read during early clock/DDR init.  0x6001600 is
 * the DCO/core divider: [31:26]=N, core = N*50MHz (N=18 -> 900MHz).
 * 0x88000258 (LMC0_DDR_PLL_CTL) is unused on this board: start.S skips the
 * LMC0 read when PRID < 0x90 (CN38xx family). */
#define OCT_MIO_DCO_FREQ     0x6001600ULL
#define OCT_MIO_DCO_FREQ_VAL 0x48000000ULL           /* [31:26]=18 -> 900MHz */
#define OCT_MIO_CPU_TYPE     0x88000258ULL
#define OCT_MIO_CPU_TYPE_VAL 0x00000080ULL           /* unused on CN38xx (unmodeled default) */
/* FPA cmd-queue block at MIO offset 0x28000000.  cvmx_cmd_queue_initialize
 * gates on bit14 of 0x28000050; bit14=1 declares FPA present so PKO can
 * allocate output buffers (0 disables the TX path and yields a garbage
 * descriptor / ADE in napi_poll). */
#define OCT_MIO_FPA_CMD_EN   0x28000050ULL
#define OCT_MIO_FPA_CMD_EN_VAL (1ULL << 14)
/* LMC0 DDR clock counter; stage-1.5 samples it twice over an IPD tick window
 * and a zero delta loops the warm reset.  Served at both 0x68 and 0x1e0
 * (DCLK_CNT_LO2, the one stage-1.5 actually samples). */
#define OCT_MIO_LMC0_DCLK_CNT_LO 0x88000068ULL
#define OCT_MIO_LMC0_DCLK_CNT_LO2 0x880001e0ULL
/* LMCX_RESET_CTL: ddr3rst=bit0, ddr3pwarm=bit1, ddr3psoft=bit2, ddr3psv=bit3.
 * Firmware writes the reset bits then polls bit3 as data-ready. */
#define OCT_MIO_LMC0_RESET_CTL 0x88000180ULL
/* LMC0 training CSRs: the firmware sets the complete bits itself on the write
 * path, so reads force them to let the polls exit immediately. */
#define OCT_MIO_LMC0_SEQ_CTL         0x88000048ULL
#define OCT_MIO_LMC0_PHY_CTL         0x88000210ULL
#define OCT_MIO_LMC0_SEQ_COMPLETE     (1ULL << 5)
#define OCT_MIO_LMC0_PHY_DSK_COMPLETE (1ULL << 49)
/* stage-1.5 computes measured = dclk_delta * k0[16] / cpu_delta, so the DCLK
 * counter must tick at the true 667MHz DDR rate. */
#define OCT_MIO_DCLK_HZ 667000000ULL  /* true DDR3 clock rate */
/* MIO_RST_BOOT (offset 0x1600): cvmx_clock_get_rate computes
 * eclk = 50MHz*c_mul (bits[35:30]) and sclk = 50MHz*pnr_mul (bits[29:24]);
 * 800MHz for both -> 0x1410000000.  romen (bit60) = 0 for SPI-NOR boot. */
#define OCT_MIO_REF_MUL (uint64_t)0x1600ULL

/* MIO_FUS_DAT3: silicon identity.  The loader chip-detect requires
 * l2c_crip (bits[34:32]) == 3, so reads return 3. */
#define OCT_MIO_FUS_DAT3 (uint64_t)0x1418ULL

/* DDR3 leveling: stage-1.5 polls WLEVEL_RANK0..3 (0x880002b0) for
 * bits[46:45]==3 and RLEVEL_RANK0..3 (0x88000280) for bits[55:54]==3; reads
 * force STATUS=3 and keep the byte-delay fields. */
#define OCT_MIO_LMC0_WLEVEL_RANK0  0x880002b0ULL    /* rank0..3 stride 8 */
#define OCT_MIO_LMC0_RLEVEL_RANK0  0x88000280ULL    /* rank0..3 stride 8 */
#define OCT_MIO_LMC0_WLEVEL_STATUS  (3ULL << 45)    /* bits[46:45]==3 done */
#define OCT_MIO_LMC0_RLEVEL_STATUS  (3ULL << 54)    /* bits[55:54]==3 done */
#define OCT_MIO_LMC0_WLEVEL_RANK_MASK ((1ULL << 45) - 1)  /* low delay fields */
#define OCT_MIO_LMC0_RLEVEL_RANK_MASK ((1ULL << 54) - 1)  /* low delay fields */

/* L2C CSRs (pa is the MIO offset).  Not contiguous: CFG 0x8000000, CTL
 * 0x80800000 and TADX_TAG 0x80a00010 bracket LMC0, so each is matched
 * individually.  State is tracked so the guest sees its own cache-as-RAM
 * setup; TADX_TAG returns valid|lock = 0x5 for the lock_line verify. */
#define OCT_MIO_L2C_CFG         0x8000000ULL   /* CVMX_L2C_CFG */
#define OCT_MIO_L2C_CTL         0x80800000ULL  /* CVMX_L2C_CTL */
#define OCT_MIO_L2C_TADX_TAG    0x80a00010ULL  /* CVMX_L2C_TADX_TAG(0) */
/* CVMX_L2C_CTL bit0 = disidxalias: set while the L2 serves the 0x01000000 CAR
 * window, cleared after the DDR relocate, which drops that window. */
#define OCT_MIO_L2C_WPAR_IOBX 0x80840200ULL  /* CVMX_L2C_WPAR_IOBX(0) */
#define OCT_MIO_LMC0_INT      0x880001f0ULL  /* CVMX_LMCX_INT(0) */
#define OCT_MIO_L2C_TADX_INT  0x80a00028ULL  /* CVMX_L2C_TADX_INT(0) */
#define OCT_MIO_L2C_BIG_CTL   0x80800030ULL  /* CVMX_L2C_BIG_CTL */
/* Boot Bus local-region CSRs: the loader writes the remap stub through LOC_ADR
 * (byte offset) + LOC_DAT (data) and jumps to the 0x10000000 alias. */
#define OCT_MIO_BOOT_LOC_CFG0   0x80ULL  /* +0x04 lo half */
#define OCT_MIO_BOOT_LOC_CFG1   0x88ULL  /* +0x04 lo half */
#define OCT_MIO_BOOT_LOC_ADR    0x90ULL  /* +0x04 lo half */
#define OCT_MIO_BOOT_LOC_DAT    0x98ULL  /* +0x04 lo half */

/* chip-ID / memory-layout CSR.  Firmware read-modify-writes the low scratch
 * bits ([1], [12:6], [13] = freq/size); a zero read yields a negative DRAM size
 * and a memset retry hang, so the default carries the CN63 identity
 * (l2c_crip=3) above the scratch range. */
#define OCT_MIO_CHIP_ID  0x08080000ULL
/* CVMX_MIO_BOOT_BIST_STAT: any set bit means "BIST FAILURE", so read 0.  The
 * firmware only fence-reads it and never consumes the value. */
#define OCT_MIO_BOOT_BIST_STAT  0xf8ULL
/* L2-as-RAM (CAR) window at phys 0x01000000: enabled while CAR is active and
 * disabled when the L2 returns to cache mode so DDR shows through. */
#define OCTEON_L2CCAR_SIZE 0x100000u   /* 1MB = full CN61xx L2 (512 sets x16 assoc x128B) */
static int oct_lmc_wlevel_idx(hwaddr pa)
{
    if (pa < OCT_MIO_LMC0_WLEVEL_RANK0) { return -1; }
    if (pa > OCT_MIO_LMC0_WLEVEL_RANK0 + 3 * 8) { return -1; }
    if (pa & 7) { return -1; }          /* 8-byte aligned */
    return (int)((pa - OCT_MIO_LMC0_WLEVEL_RANK0) >> 3);
}

static int oct_lmc_rlevel_idx(hwaddr pa)
{
    if (pa < OCT_MIO_LMC0_RLEVEL_RANK0) { return -1; }
    if (pa > OCT_MIO_LMC0_RLEVEL_RANK0 + 3 * 8) { return -1; }
    if (pa & 7) { return -1; }          /* 8-byte aligned */
    return (int)((pa - OCT_MIO_LMC0_RLEVEL_RANK0) >> 3);
}

/* Rest of the CAR window: reads 0 (DDR is zero before training), writes drop. */
static uint64_t oct_l2c_car_spill_read(void *opaque, hwaddr pa, unsigned size)
{
    return 0;
}

static void oct_l2c_car_spill_write(void *opaque, hwaddr pa,
                                    uint64_t data, unsigned size)
{
}

const MemoryRegionOps oct_l2c_car_spill_ops = {
    .read  = oct_l2c_car_spill_read,
    .write = oct_l2c_car_spill_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};
static uint64_t oct_mio_read(void *opaque, hwaddr pa, unsigned size)
{
    uint64_t val = 0;
    if (pa == OCT_MIO_L2C_CFG || pa == OCT_MIO_L2C_CTL ||
        pa == OCT_MIO_L2C_TADX_TAG || pa == OCT_MIO_L2C_WPAR_IOBX ||
        pa == OCT_MIO_LMC0_INT || pa == OCT_MIO_L2C_TADX_INT ||
        pa == OCT_MIO_L2C_BIG_CTL) {
        /* Tracked L2C CSR state; TADX_TAG reports valid|lock. */
        if (pa == OCT_MIO_L2C_CFG) {
            val = octeon_soc.csr.l2c_cfg;
        } else if (pa == OCT_MIO_L2C_CTL) {
            val = octeon_soc.csr.l2c_ctl;
        } else if (pa == OCT_MIO_L2C_TADX_TAG) {
            val = 0x5;
        } else if (pa == OCT_MIO_L2C_WPAR_IOBX) {
            val = octeon_soc.csr.l2c_wpar_iobx;
        } else if (pa == OCT_MIO_LMC0_INT) {
            val = octeon_soc.csr.lmc0_int;
        } else if (pa == OCT_MIO_L2C_TADX_INT) {
            val = octeon_soc.csr.l2c_tadx_int;
        } else if (pa == OCT_MIO_L2C_BIG_CTL) {
            val = octeon_soc.csr.l2c_big_ctl;
        } else {
            val = 0;
        }
        return val;
    }
    if ((pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG0 ||
        (pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG1 ||
        (pa & ~4ULL) == OCT_MIO_BOOT_LOC_ADR) {
        /* Boot Bus CSRs: fence reads must see the written values. */
        if ((pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG0) {
            val = octeon_soc.csr.boot_loc_cfg[0];
        } else if ((pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG1) {
            val = octeon_soc.csr.boot_loc_cfg[1];
        } else {
            val = octeon_soc.csr.boot_loc_adr;
        }
        return val;
    }
    if (pa == OCT_MIO_DCO_FREQ) {
        val = OCT_MIO_DCO_FREQ_VAL;
    } else if (pa == OCT_MIO_CPU_TYPE) {
        val = OCT_MIO_CPU_TYPE_VAL;
    } else if (pa == OCT_MIO_FPA_CMD_EN) {
        val = OCT_MIO_FPA_CMD_EN_VAL;
    } else if (pa == OCT_MIO_LMC0_DCLK_CNT_LO) {
        uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        val = muldiv64(now, OCT_MIO_DCLK_HZ, NANOSECONDS_PER_SECOND);
    } else if (pa == OCT_MIO_LMC0_DCLK_CNT_LO2) {
        uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        val = muldiv64(now, OCT_MIO_DCLK_HZ, NANOSECONDS_PER_SECOND);
    } else if (pa == OCT_MIO_LMC0_RESET_CTL) {
        /* Return the reset bits as written, bit3 (data-ready) forced. */
        val = octeon_soc.csr.lmc_reset_ctl | (1ULL << 3);
    } else if ((pa & ~4ULL) == OCT_MIO_REF_MUL) {
        /* TCG splits the ld into two 32-bit reads: slice big-endian. */
        val = ((uint64_t)16 << 32) | ((uint64_t)16 << 30) | ((uint64_t)16 << 24);
        if (size == 4) {
            if (pa & 4) {
                val = val & 0xffffffffULL;
            } else {
                val = val >> 32;
            }
        }
    } else if (pa == OCT_MIO_FUS_DAT3) {
        /* l2c_crip = 3 in bits[34:32]; low word 0 for `dextu a0,a0,0x20,0x3`. */
        val = (uint64_t)3 << 32;
    } else if (pa == OCT_MIO_LMC0_SEQ_CTL) {
        /* Force SEQ_COMPLETE so the completion poll exits. */
        val = octeon_soc.csr.lmc_seq_ctl | OCT_MIO_LMC0_SEQ_COMPLETE;
    } else if (pa == OCT_MIO_LMC0_PHY_CTL) {
        val = octeon_soc.csr.lmc_phy_ctl | OCT_MIO_LMC0_PHY_DSK_COMPLETE;
    } else if (oct_lmc_wlevel_idx(pa) >= 0) {
        /* Force STATUS=3 so the poll exits; keep the byte-delay fields. */
        val = (octeon_soc.csr.lmc_wlevel[oct_lmc_wlevel_idx(pa)] &
               OCT_MIO_LMC0_WLEVEL_RANK_MASK) | OCT_MIO_LMC0_WLEVEL_STATUS;
        oct_ddr_gate_open_fn();   /* DDR3 write-leveling done -> DDR usable */
    } else if (oct_lmc_rlevel_idx(pa) >= 0) {
        /* Force STATUS=3 so the poll exits; keep the deskew fields. */
        val = (octeon_soc.csr.lmc_rlevel[oct_lmc_rlevel_idx(pa)] &
               OCT_MIO_LMC0_RLEVEL_RANK_MASK) | OCT_MIO_LMC0_RLEVEL_STATUS;
        oct_ddr_gate_open_fn();   /* DDR3 read-leveling done -> DDR usable */
    } else if (pa == OCT_MIO_CHIP_ID) {
        val = octeon_soc.csr.chip_id;
    } else if (pa == OCT_MIO_BOOT_BIST_STAT) {
        val = 0ULL;
    } else if ((pa & ~4ULL) == OCT_MIO_QLMX_CFG2 ||
               (pa & ~4ULL) == OCT_MIO_QLMX_CFG0) {
        /* qlm_cfg[3:0]==2 -> SGMII (4 ports); iface1 (QLM0) stays disabled.
         * TCG splits a 64-bit ld into two 32-bit reads and the qlm fields live
         * in the low half, so the odd offset carries the pattern, the even 0. */
        uint64_t qlmv = ((pa & ~4ULL) == OCT_MIO_QLMX_CFG2) ? 0x2ULL : 0x0ULL;
        if (size == 4) {
            val = (pa & 4) ? (qlmv & 0xffffffffULL) : (qlmv >> 32);
        } else {
            val = qlmv;
        }
    }
    return val;
}

static void oct_mio_write(void *opaque, hwaddr pa, uint64_t val, unsigned size)
{
    int idx;
    if (pa == OCT_MIO_CHIP_ID) {
        octeon_soc.csr.chip_id = val;   /* keep the firmware's RMW value */
        return;
    }
    if (pa == OCT_MIO_L2C_CFG || pa == OCT_MIO_L2C_CTL ||
        pa == OCT_MIO_L2C_TADX_TAG || pa == OCT_MIO_L2C_WPAR_IOBX ||
        pa == OCT_MIO_LMC0_INT || pa == OCT_MIO_L2C_TADX_INT ||
        pa == OCT_MIO_L2C_BIG_CTL) {
        /* Track the state.  Clearing disidxalias returns the L2 to cache mode
         * after the DDR relocate, so the CAR window must be disabled or it
         * keeps shadowing DDR at 0x01000000. */
        if (pa == OCT_MIO_L2C_CFG) {
            octeon_soc.csr.l2c_cfg = val;
        } else if (pa == OCT_MIO_L2C_CTL) {
            if ((octeon_soc.csr.l2c_ctl & OCT_L2C_CTL_DISIDXALIAS) &&
                !(val & OCT_L2C_CTL_DISIDXALIAS)) {
                if (octeon_soc.l2c_car) {
                    memory_region_set_enabled(octeon_soc.l2c_car, false);
                }
            }
            octeon_soc.csr.l2c_ctl = val;
        } else if (pa == OCT_MIO_L2C_WPAR_IOBX) {
            octeon_soc.csr.l2c_wpar_iobx = val;
        } else if (pa == OCT_MIO_LMC0_INT) {
            octeon_soc.csr.lmc0_int = val;
        } else if (pa == OCT_MIO_L2C_TADX_INT) {
            octeon_soc.csr.l2c_tadx_int = val;
        } else if (pa == OCT_MIO_L2C_BIG_CTL) {
            octeon_soc.csr.l2c_big_ctl = val;
        }
        return;
    }
    idx = oct_lmc_wlevel_idx(pa);
    if (idx >= 0) {
        octeon_soc.csr.lmc_wlevel[idx] = val & OCT_MIO_LMC0_WLEVEL_RANK_MASK;
    }
    idx = oct_lmc_rlevel_idx(pa);
    if (idx >= 0) {
        octeon_soc.csr.lmc_rlevel[idx] = val & OCT_MIO_LMC0_RLEVEL_RANK_MASK;
    }
    if (pa == OCT_MIO_LMC0_RESET_CTL) {
        /* Capture the reset bits; bit3 is still forced on read. */
        octeon_soc.csr.lmc_reset_ctl = val & 0xf;
    }
    if (pa == OCT_MIO_LMC0_SEQ_CTL) {
        octeon_soc.csr.lmc_seq_ctl = val;
    }
    if (pa == OCT_MIO_LMC0_PHY_CTL) {
        octeon_soc.csr.lmc_phy_ctl = val;
    }
    if ((pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG0 ||
        (pa & ~4ULL) == OCT_MIO_BOOT_LOC_CFG1 ||
        (pa & ~4ULL) == OCT_MIO_BOOT_LOC_ADR ||
        (pa & ~4ULL) == OCT_MIO_BOOT_LOC_DAT) {
        /* LOC_CFGX tracks the window base, LOC_ADR the byte offset; a LOC_DAT
         * write pushes data into boot-bus RAM. */
        hwaddr reg = pa & ~4ULL;   /* register ID, ignoring lo-half offset */
        uint64_t *cfg = (reg == OCT_MIO_BOOT_LOC_CFG0) ?
                        &octeon_soc.csr.boot_loc_cfg[0] :
                        (reg == OCT_MIO_BOOT_LOC_CFG1) ?
                        &octeon_soc.csr.boot_loc_cfg[1] : NULL;
        if (reg == OCT_MIO_BOOT_LOC_ADR) {
            if (size == 8) {
                octeon_soc.csr.boot_loc_adr = val;
            } else if ((pa & 4) == 0) {          /* hi half */
                octeon_soc.csr.boot_loc_adr =
                    (octeon_soc.csr.boot_loc_adr & 0xffffffffULL) | (val << 32);
            } else {                             /* lo half */
                octeon_soc.csr.boot_loc_adr =
                    (octeon_soc.csr.boot_loc_adr & ~0xffffffffULL) |
                    (val & 0xffffffffULL);
            }
        } else if (cfg) {
            if (size == 8) {
                *cfg = val;
            } else if ((pa & 4) == 0) {          /* hi half */
                *cfg = (*cfg & 0xffffffffULL) | (val << 32);
            } else {                             /* lo half */
                *cfg = (*cfg & ~0xffffffffULL) | (val & 0xffffffffULL);
            }
        } else if (octeon_soc.bootloc_ram) {
            /* LOC_DAT: 8-byte big-endian word at the current LOC_ADR byte
             * offset of the 0x10000000 alias; hardware auto-increments adr by
             * the access size, so a hi+lo 4-byte pair advances one word. */
            uint64_t off = octeon_soc.csr.boot_loc_adr;
            uint8_t buf[8];
            if (size == 8) {
                stq_be_p(buf, val);
            } else {
                stl_be_p(buf, (uint32_t)val);
            }
            physical_memory_write(0x10000000ULL + off, buf, size);
            octeon_soc.csr.boot_loc_adr += size;
        }
        return;
    }
}

const MemoryRegionOps oct_mio_ops = {
    .read = oct_mio_read,
    .write = oct_mio_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};
