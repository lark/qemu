/*
 * Arbator platform: OCTEON boot and SMP secondary-release model.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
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
 * H3C SMP descriptor probed by the guest's octeon_smp_setup: magic 0xaabbcc01
 * at phys 0x700 makes the kernel take *(0x718) as the hotplug third ptr, and
 * that ptr gates octeon_cpu_callback()'s CPU_UP_PREPARE (0 -> -EINVAL, CPU1
 * never launches).  Read-only high-priority overlay over plain low RAM.
 */

static uint64_t oct_h3c_bootdesc_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    /* BE byte-map: 4-byte magic at +0 and the 64-bit boot vector at +0x18, a
     * byte at a time so short/split reads still yield the right BE bytes. */
    for (unsigned i = 0; i < size; i++) {
        uint64_t abs = off + i;          /* absolute byte offset within the 0x40 desc */
        unsigned byte;
        if (abs < 4) {                   /* +0 .. +3 : magic word (BE) */
            byte = (OCT_H3C_MAGIC >> (8 * (3 - abs))) & 0xff;
        } else if (abs >= 0x18 && abs < 0x20) {  /* +0x18..+0x1f: bootptr (BE) */
            uint64_t p = OCT_H3C_PTR;
            byte = (p >> (8 * (7 - (abs - 0x18)))) & 0xff;
        } else if (abs < 8) {            /* +0x4..+0x7 : descriptor reserved, non-zero */
            byte = 0xaa;
        } else {
            byte = (abs == 0x8) ? 0xbb : 0;
        }
        v = (v << 8) | byte;
    }
    return v;
}

static void oct_h3c_bootdesc_write(void *opaque, hwaddr off, uint64_t val,
                                   unsigned size)
{
}

const MemoryRegionOps oct_h3c_bootdesc_ops = {
    .read = oct_h3c_bootdesc_read,
    .write = oct_h3c_bootdesc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/*
 * CN71x BootROM-style secondary release.  The guest's octeon_spin_wait_boot()
 * spins on octeon_processor_boot (phys 0x7c9a50); round-robin TCG does not
 * reschedule the secondary promptly, so hook that store and relocate CPU1 to
 * smp_bootstrap() with the gp/sp the main core stashed at 0x801008/0x801010.
 */
#define OCT_BOOT_GLOBAL_SIZE  0x8
#define OCT_HAND_GP_PHYS      0x0000000000801008ULL   /* gp stashed by main   */
#define OCT_HAND_SP_PHYS      0x0000000000801010ULL   /* sp stashed by main   */
#define OCT_SMP_BOOTSTRAP_VA  0xffffffff8058b79cULL   /* <smp_bootstrap>      */

static uint64_t oct_boot_global_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | ((octeon_soc.boot_global >> (8 * (7 - off - i))) & 0xff);
    }
    return v;
}

static void oct_bootrom_release_cpu1(void);

static void oct_boot_global_write(void *opaque, hwaddr off, uint64_t val,
                                  unsigned size)
{
    /* Shadow the store so later guest reads of this RAM word see plain RAM. */
    for (unsigned i = 0; i < size; i++) {
        unsigned rel = off + size - 1 - i;
        octeon_soc.boot_global &= ~(0xffULL << (8 * (7 - rel)));
        octeon_soc.boot_global |=
            ((val >> (8 * i)) & 0xffULL) << (8 * (7 - rel));
    }
    if (val != 0 && !octeon_soc.smp.cpu1_launched) {
        oct_bootrom_release_cpu1();
    }
}

const MemoryRegionOps oct_boot_global_ops = {
    .read  = oct_boot_global_read,
    .write = oct_boot_global_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* Read an 8-byte big-endian value straight out of main DDR RAM. */
static uint64_t oct_ram_ldq_be(const uint8_t *p)
{
    return ((uint64_t)p[0] << 56) | ((uint64_t)p[1] << 48) |
           ((uint64_t)p[2] << 40) | ((uint64_t)p[3] << 32) |
           ((uint64_t)p[4] << 24) | ((uint64_t)p[5] << 16) |
           ((uint64_t)p[6] << 8)  | (uint64_t)p[7];
}

/* DDR is unmapped until firmware initializes it, so early accesses fall into
 * octeon.catchall and are flagged as model gaps; oct_ddr_gate_open_fn() re-maps
 * [0, ddr_size) once DDR3 training (WLEVEL/RLEVEL STATUS=3) completes. */

/*
 * BootROM stand-in: the main core just stored its coreid, so relocate CPU1 to
 * smp_bootstrap() from the main core's context (safe to poke the other vCPU).
 */
static void oct_bootrom_release_cpu1(void)
{
    if (octeon_soc.smp.cpu1_launched) {
        return;
    }
    MIPSCPU *mcpu1 = octeon_soc.smp.cpu1;
    if (!mcpu1) {
        octeon_soc.smp.cpu1 = MIPS_CPU(qemu_get_cpu(1));
        mcpu1 = octeon_soc.smp.cpu1;
    }
    CPUState *cs = CPU(mcpu1);
    if (cs->cpu_index == 0) {
        return;   /* guard the CPU0 (main) object, not a secondary */
    }
    if (octeon_soc.ddr_ram) {
        uint8_t *rp = memory_region_get_ram_ptr(octeon_soc.ddr_ram);
        mcpu1->env.active_tc.gpr[28] = oct_ram_ldq_be(rp + OCT_HAND_GP_PHYS);
        mcpu1->env.active_tc.gpr[29] = oct_ram_ldq_be(rp + OCT_HAND_SP_PHYS);
    }
    mcpu1->env.active_tc.PC = OCT_SMP_BOOTSTRAP_VA;
    cs->halted = 0;
    mcpu1->env.active_tc.CP0_TCHalt = 0;
    qemu_cpu_kick(cs);
    /* Pre-arm CIU line 33 (MBOX1): the secondary never arms its own MBOX line,
     * so an IPI would be gated out by (pending & en0) == 0 and stay halted. */
    octeon_soc.ciu.en0[1] |= (1ULL << (CIU_MBOX_BASE_LINE + 1));
    octeon_soc.smp.cpu1_launched = true;
    info_report("Octeon: BootROM-release CPU1 -> smp_bootstrap gp=0x%" PRIx64
                " sp=0x%" PRIx64,
                mcpu1->env.active_tc.gpr[28],
                mcpu1->env.active_tc.gpr[29]);
}

/* Re-map DDR once the firmware has initialized it (idempotent). */
void oct_ddr_gate_open_fn(void)
{
    if (octeon_soc.ddr_gate_open || !octeon_soc.ddr_ram) {
        return;
    }
    octeon_soc.ddr_gate_open = true;
    memory_region_set_enabled(octeon_soc.ddr_ram, true);
    info_report("Octeon: DDR gate OPEN (DDR init done): [0,%#"PRIx64") "
                "remapped to main RAM", octeon_soc.ddr_size);
    /* Mask-BootROM stand-in: DDR is writable now, so lay the low-DDR descriptor
     * chain the stage-1.5 loader reads through the kseg2 c0 window (phys
     * 0x012a3e68), the bootinfo CRC region (0x1000..0x2000) and bootmem @0x0. */
    arbator_octeon_lay_low_bootinfo();
}

/*
 * Boot-time clock multiplier (cvmx_clock_get_rate c_mul): stage-1.5 reads
 * bits[18:22] as N and uses ref = N * 50MHz as the DDR reference ratio, so
 * N=16 -> 800MHz for the simulated DDR3.  Address is DIAG/RST base + 0x1e8.
 */
#define OCT_BOOT_FREQ_MUL_OFF 0x1e8ULL
#define OCT_BOOT_FREQ_C_MUL  16       /* bits[18:22]; ref = 16*50MHz=800MHz */
static uint64_t oct_boot_freq_read(void *opaque, hwaddr off, unsigned size)
{
    if ((off & ~7ULL) == (OCT_BOOT_FREQ_MUL_OFF & ~7ULL)) {
        return (uint64_t)OCT_BOOT_FREQ_C_MUL << 18;
    }
    return 0;
}

static void oct_boot_freq_write(void *opaque, hwaddr off, uint64_t val,
                                unsigned size)
{
}

const MemoryRegionOps oct_boot_freq_ops = {
    .read = oct_boot_freq_read,
    .write = oct_boot_freq_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

void octeon_install_exception_stub(void)
{
    /* Minimal general-exception handler at phys 0x180 (BEV=0): prom_init runs
     * before trap_init, so an unaligned store would otherwise loop forever
     * through the zeroed exception vectors. */
    static const uint32_t exc_handler_be[5] = {
        0x401A7000,  /* mfc0  k0, $14      EPC -> k0               */
        0x675A0004,  /* daddiu k0, k0, 4    skip faulting instruction*/
        0x409A7000,  /* mtc0  k0, $14      k0 -> EPC               */
        0x00000000,  /* nop                 hazard barrier          */
        0x42000018,  /* eret                return from exception   */
    };
    uint8_t buf[20];
    for (int i = 0; i < 5; i++) {
        stl_be_p(buf + i * 4, exc_handler_be[i]);
    }
    arbator_boot_write(0x180, buf, sizeof(buf));
    info_report("Octeon: minimal exception handler at phys 0x180 "
                "(skip-instruction + eret)");
}

