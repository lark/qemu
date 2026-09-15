/*
 * Arbator platform: OCTEON Central Interrupt Unit (CIU) model, phys
 * 0x0001070000000000.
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


/* CIU CSR block (cvmx-csr-db): wdog 0x500, pp_poke 0x580, pp_rst 0x700,
 * pp_dbg 0x708, gstop 0x710, nmi 0x718, fuse 0x728, bist 0x730, soft_*; writes
 * are absorbed, reads return reset values. */
#define OCTEON_CIU_BASE   0x0001070000000000ULL
/* CN61xx CIU spans 0x0..0x7000 (EN0 W1S/W1C at 0x6200/0x2200).  FUSE bit i
 * marks physical core i present; 0 makes firmware think there are no cores. */
#define OCTEON_CIU_SIZE   0x7000
#define OCT_CIU_FUSE_OFF  0x728ULL

/* Routing: MIO_UART0 is CIU line 34 (SUM0 bit 34); plat_irq_dispatch pushes CIU
 * lines 0..63 into octeon_irq_ip2_ciu, which reads per-core SUM0 at offset
 * 0x0 + core*16, so the core sees UART0 as IP2.  IP2 asserts only when
 * (pending & en0) != 0, matching the kernel's own AND. */
#define CIU_EN0_W1S_OFF     0x6200
/* Classic CIU EN0 (index 0): W1S set / W1C clear regs used by
 * octeon_irq_ciu_enable*; value is the SUM0 64-line mask (UART0 = bit 34). */
#define CIU_EN0_OFF         0x200
#define CIU_EN0_W1C_OFF     0x2200
#define CIU_EN0_W1S_OFF     0x6200
/* CIU NMI poke: a per-core bitmask releases the secondary; the model answers by
 * pointing it at octeon_hotplug_entry (OCT_H3C_PTR) and unhalting it. */
#define CIU_NMI_OFF         0x718
/* MBOX: a write to MBOX_SET_n (0x600 + n*8) raises core n's mailbox IPI, read +
 * W1C via MBOX_CLR_n (0x680 + n*8); the receiver line is CIU 32+n. */
#define CIU_MBOX_SET0_OFF   0x600
#define CIU_MBOX_SET_STRIDE 0x8
#define CIU_MBOX_CLR0_OFF   0x680
#define CIU_GPIO_RX_OFF     0x880   /* CN7x GPIOIN (input pin levels)     */
#define CIU_GPIO_CLR_OFF    0x888   /* CN7x GPIOTX/CLR W1C (drive-low)     */
#define CIU_GPIO_SET_OFF    0x890   /* CN7x GPIO SET W1S (drive-high)      */

void oct_ciu_update(int core)
{
    if (core < 0 || core >= OCTEON_MAX_CORES) {
        return;
    }
    bool active = (octeon_soc.ciu.pending0[core] &
                   octeon_soc.ciu.en0[core]) != 0;
    qemu_set_irq(octeon_soc.ciu.cpu_ip2[core], active);
}

/* UART0 line: level-triggered into SUM0 bit 34 on the console core. */
void oct_ciu_set_uart0_line(void *opaque, int irq, int level)
{
    if (level) {
        octeon_soc.ciu.pending0[0] |= (1ULL << CIU_UART0_LINE);
    } else {
        octeon_soc.ciu.pending0[0] &= ~(1ULL << CIU_UART0_LINE);
    }
    oct_ciu_update(0);
}


/*
 * Each core indexes its own SUM0/EN0; current_cpu is the accessor, falling back
 * to core 0 when no CPU context is live (reset probing).
 */
static int oct_ciu_access_core(void)
{
    int core = 0;
    if (current_cpu) {
        core = CPU(current_cpu)->cpu_index;
    }
    if (core < 0 || core >= OCTEON_MAX_CORES) {
        core = 0;
    }
    return core;
}

static uint64_t oct_ciu_read(void *opaque, hwaddr pa, unsigned size)
{
    uint64_t val = 0;
    if (pa == OCT_CIU_FUSE_OFF) {
        /* Report both physical cores present (PP0 + PP1). */
        val = (1ULL << OCTEON_MAX_CORES) - 1;
    } else if ((pa >= CIU_MBOX_CLR0_OFF) && (pa < CIU_MBOX_CLR0_OFF +
                     OCTEON_MAX_CORES * CIU_MBOX_SET_STRIDE)) {
        /* MBOX_CLR_n: return the pending bits; the guest clears them by W1C. */
        int box = (int)((pa - CIU_MBOX_CLR0_OFF) / CIU_MBOX_SET_STRIDE);
        if (box >= 0 && box < OCTEON_MAX_CORES) {
            val = octeon_soc.ciu.mbox[box];
        } else {
            val = 0;
        }
    } else if (pa == 0x0) {
        /* SUM0 raw pending, read on every IP2 dispatch. */
        val = octeon_soc.ciu.pending0[oct_ciu_access_core()];
    } else if (pa == CIU_EN0_OFF || pa == CIU_EN0_W1S_OFF ||
               pa == CIU_EN0_W1C_OFF) {
        val = octeon_soc.ciu.en0[oct_ciu_access_core()];
    } else if (pa == CIU_GPIO_RX_OFF) {
        /* GPIO input pins (SFP I2C bit-bang): no module fitted, so all lines read
         * high = NACK / "no SFP", terminating the probe instead of retrying forever. */
        val = ~0ULL;
    } else {
        /* Unmodelled register: all-ones, like the catch-all, so it never looks
         * like an asserted-then-cleared edge the firmware could spin on. */
        val = ~0ULL;
    }
    return val;
}

static void oct_ciu_write(void *opaque, hwaddr pa, uint64_t val, unsigned size)
{
    int core = oct_ciu_access_core();
    /* MBOX IPI delivery: set/clear the target's mailbox line (CIU 32+n); IP2
     * only asserts once (en0 & line) is armed. */
    if ((pa >= CIU_MBOX_SET0_OFF) &&
        (pa < CIU_MBOX_SET0_OFF + OCTEON_MAX_CORES * CIU_MBOX_SET_STRIDE)) {
        int box = (int)((pa - CIU_MBOX_SET0_OFF) / CIU_MBOX_SET_STRIDE);
        if (box >= 0 && box < OCTEON_MAX_CORES) {
            octeon_soc.ciu.mbox[box] |= val;
            if (octeon_soc.ciu.mbox[box]) {
                octeon_soc.ciu.pending0[box] |=
                    (1ULL << (CIU_MBOX_BASE_LINE + box));
                oct_ciu_update(box);
            }
        }
        return;
    } else if ((pa >= CIU_MBOX_CLR0_OFF) &&
               (pa < CIU_MBOX_CLR0_OFF + OCTEON_MAX_CORES * CIU_MBOX_SET_STRIDE)) {
        int box = (int)((pa - CIU_MBOX_CLR0_OFF) / CIU_MBOX_SET_STRIDE);
        if (box >= 0 && box < OCTEON_MAX_CORES) {
            octeon_soc.ciu.mbox[box] &= ~val;   /* write-1-clear */
            if (octeon_soc.ciu.mbox[box] == 0) {
                octeon_soc.ciu.pending0[box] &=
                    ~(1ULL << (CIU_MBOX_BASE_LINE + box));
            }
            oct_ciu_update(box);
        }
        return;
    }
    if (pa == CIU_NMI_OFF) {
        /* NMI poke: redirect each set core at octeon_hotplug_entry (OCT_H3C_PTR),
         * which self-bootstraps sp/gp, and unhalt it. */
        for (int n = 0; n < OCTEON_MAX_CORES; n++) {
            if (!(val & (1ULL << n)) || n == core) {
                continue;
            }
            CPUState *ccs = qemu_get_cpu(n);
            if (!ccs) {
                continue;
            }
            MIPSCPU *mcpu = MIPS_CPU(ccs);
            mcpu->env.CP0_HWREna |= 1;
            mcpu->env.active_tc.PC = (target_ulong)OCT_H3C_PTR;
            ccs->halted = 0;
            mcpu->env.active_tc.CP0_TCHalt = 0;
            qemu_cpu_kick(ccs);
            info_report("Octeon: CIU NMI poke core %d -> octeon_hotplug_entry "
                        "0x%" PRIx64, n, (uint64_t)OCT_H3C_PTR);
        }
    } else if (pa == CIU_EN0_OFF) {
        /* Legacy direct EN0: overwrite the enable mask for SUM0 lines. */
        octeon_soc.ciu.en0[core] = val;
        oct_ciu_update(core);
    } else if (pa == CIU_EN0_W1S_OFF) {
        /* CIU_INTX_EN0_W1S: write-1-set, OR the bits into EN0. */
        octeon_soc.ciu.en0[core] |= val;
        oct_ciu_update(core);
    } else if (pa == CIU_EN0_W1C_OFF) {
        /* CIU_INTX_EN0_W1C: write-1-clear, AND-NOT the bit(s) out of EN0. */
        octeon_soc.ciu.en0[core] &= ~val;
        oct_ciu_update(core);
    } else if (pa == CIU_GPIO_SET_OFF) {
        /* CN7x GPIO SET W1S: drive pins high. */
        octeon_soc.ciu.gpio[core] |= val;
    } else if (pa == CIU_GPIO_CLR_OFF) {
        /* CN7x GPIO CLR W1C: drive pins low. */
        octeon_soc.ciu.gpio[core] &= ~val;
    }
    /* ACK at 0x0/0x108, EN1 and other offsets are absorbed (UART is level-triggered). */
}

const MemoryRegionOps oct_ciu_ops = {
    .read = oct_ciu_read,
    .write = oct_ciu_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};
