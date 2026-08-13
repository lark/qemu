/* Arbator Platform Emulation - Realtek (RTL8198D) machine init path:
 * GIC/GCR, INTC + TC0, RTL9607C switch, RTL8686 GMAC, "Otto" SPI-NOR,
 * UART and peripheral stubs.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/clock.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/char/serial.h"
#include "hw/misc/unimp.h"
#include "hw/ssi/ssi.h"
#include "hw/intc/mips_gic.h"
#include "hw/misc/mips_cmgcr.h"
#include "hw/net/switch_core.h"
#include "target/mips/cpu.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/address-spaces.h"
#include "system/block-backend-global-state.h"
#include "system/block-backend-io.h"
#include "system/memory.h"
#include "exec/cpu-common.h"
#include CONFIG_DEVICES
#include "hw/arbator/arbator-urm.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"

/* ============ RTL8686 GMAC0 CPU port ============ */
#define RTL_GMAC0_BASE  0x18012000
/* GIC shared interrupt 36 for GMAC0 (DTS: interrupts = <0 0x24 0x04>). */
#define RTL_GMAC0_GIC_IRQ 36

/* ============ Realtek "Otto" SPI-NOR controller, 0x18001200 ============ */
#define RTL_SPI_BASE   0x18001200

#define RTL_MC_BASE      0x18001000
#define RTL_OCP_PLL_BASE 0x18000000
#define RTL_ICTL_BASE    0x18003000
#define RTL_SW_BASE      0x1b000000

/* Unmodelled peripherals get unimp regions so early boot MMIO does not fault. */
static const struct {
    const char *name;
    hwaddr      base;
    hwaddr      size;
} rtl_mmio_stubs[] = {
    { "rtl.gimr",       0x18003000, 0x20    },  /* GIMR/GISR/IRR0-3 */
    { "rtl.tc",         0x18003100, 0x100   },  /* TC timer base */
    { "rtl.gmac1",      0x18014000, 0x2000  },
    { "rtl.gmac2",      0x18016000, 0x2000  },
    { "rtl.gpio",       0x1B000038, 0x40    },  /* rtk,gpio data regs */
    /* PCIe host windows: kseg1 0xB8B0xxxx..0xB8B3xxxx -> phys 0x18b0xxxx. */
    { "rtl.pcie0",      0x18b00000, 0x20000 },  /* PCIE0 H_CFG/H_EXT/D_*  */
    { "rtl.pcie1",      0x18b20000, 0x20000 },  /* PCIE1 H_CFG/H_EXT/D_*  */
    /* External NOR window: luna_snof_g3 remap target, kseg1 0xBFC00000. */
    { "rtl.norsf",      0x1fc00000, 0x800000  },
    /* DesignWare APB ictl (DTS ictl@1f000000): probed twice, then unused. */
    { "rtl.dw-ictl",    0x1f000000, 0x100   },
};

/* ============ MIPS GIC + CM as interrupt/clocksource ============ */
/* 4.4 rtl9603cvd enables its GIC clocksource/clockevent only when
 * mips_cm_probe() succeeds (Config3.CMGCR + mapped GCR), else INTC+TC0
 * registers none and jiffies stall.  Config3 is re-applied on reset. */
#define RTL_GIC_BASE  0x1fbc0000
#define RTL_GIC_SIZE  0x00020000
#define RTL_GCR_BASE  0x1fbf8000

/* UART level IRQ on GIC pin 23 (DTS shared int 23, = pin index). */
#define RTL_UART_GIC_IRQ 23

static DeviceState *rtl_gic_dev;

static void rtl_cpu_gic_reset(void *opaque)
{
    MIPSCPU *cpu = opaque;

    cpu->env.CP0_Config3 |= 1 << CP0C3_CMGCR;
    cpu->env.CP0_CMGCRBase = RTL_GCR_BASE >> 4;
}

/* ============ RTL8198D frequency table ============ */
/* Boot ROM passes in a0 a pointer to a 16-bit MHz table U-Boot copies for
 * its banner; halfwords [0..4] = CPU, RLX5281, DDR, LX, SCLK. */
#define RTL_FREQ_TABLE_PHYS   0x0F000000   /* in 256MB RAM, above U-Boot */
#define RTL_FREQ_TABLE_VIRT   0x8F000000
#define RTL_FREQ_CPU          900          /* MIPS 34Kc core             */
#define RTL_FREQ_RLX5281      900          /* RLX5281 core               */
#define RTL_FREQ_DDR          500          /* DDR3-1000                  */
#define RTL_FREQ_LX           200          /* system bus                 */
#define RTL_FREQ_SCLK         200

static void rtl_freq_table_reset(void *opaque)
{
    MIPSCPU *cpu = opaque;
    uint8_t raw[16];

    /* The guest reads halfwords with big-endian lhu, so store BE. */
    stw_be_p(raw + 0x0, RTL_FREQ_CPU);
    stw_be_p(raw + 0x2, RTL_FREQ_RLX5281);
    stw_be_p(raw + 0x4, RTL_FREQ_DDR);
    stw_be_p(raw + 0x6, RTL_FREQ_LX);
    stw_be_p(raw + 0x8, RTL_FREQ_SCLK);
    memset(raw + 0xa, 0, sizeof(raw) - 0xa);

    physical_memory_write(RTL_FREQ_TABLE_PHYS, raw, sizeof(raw));
    cpu->env.active_tc.gpr[4] = RTL_FREQ_TABLE_VIRT;
}

/* Create/map GIC + GCR; VPs bind from first_cpu in realize. */
static void rtl_gic_install(MachineState *machine)
{
    unsigned int num_vp = machine->smp.cpus;

    DeviceState *gic = qdev_new(TYPE_MIPS_GIC);
    object_property_set_uint(OBJECT(gic), "num-vp", num_vp, &error_fatal);
    object_property_set_uint(OBJECT(gic), "num-irq", 128, &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gic), &error_fatal);
    rtl_gic_dev = gic;
    MemoryRegion *gic_mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(gic), 0);
    memory_region_add_subregion(get_system_memory(), RTL_GIC_BASE, gic_mr);

    DeviceState *gcr = qdev_new(TYPE_MIPS_GCR);
    object_property_set_uint(OBJECT(gcr), "num-vp", num_vp, &error_fatal);
    object_property_set_link(OBJECT(gcr), "gic", OBJECT(gic_mr), &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(gcr), &error_fatal);
    MemoryRegion *gcr_mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(gcr), 0);
    memory_region_add_subregion(get_system_memory(), RTL_GCR_BASE, gcr_mr);
}

/* U-Boot load target; MSDK stage1 runs PIC, so entry is its link address. */
#define RTL_UBOOT_LOAD_PHYS  0x06c00000
#define RTL_UBOOT_ENTRY      0x86c00000

/* mmapped SPI-NOR window at 0x14000000 (kseg1 0x94000000): kernel physmap
 * probe and U-Boot's bootm of the k0 uImage at flash offset 0x140000. */
#define RTL_FLASH_MM_BASE     0x14000000
#define RTL_KERNEL_LOAD_PHYS  0x14140000   /* flash mm offset 0x140000 = k0 partition */
#define RTL_KERNEL_LOAD_VIRT  0x94140000

void arbator_rtl_machine_init(ArbatorMachineCtx *ctx)
{
    MachineState *machine = ctx->machine;
    const ArbatorPlatformDesc *desc = ctx->desc;
    ArbatorMachineState *ams = ARBATOR_MACHINE(machine);
    MIPSCPU *cpu;

    arbator_machine_prepare(ctx);
    cpu = ctx->cpu;

    /* GIC/GCR + CMGCR bit, plus the stage1 frequency table read via a0. */
    qemu_register_reset(rtl_cpu_gic_reset, cpu);
    qemu_register_reset(rtl_freq_table_reset, cpu);
    rtl_gic_install(machine);

    memory_region_add_subregion(get_system_memory(), 0, machine->ram);

    arbator_urm_add_region("ddr", 0, machine->ram_size, 4);
    arbator_urm_publish();

    /* ns16550a @ 0x18002000; IRQ to GIC shared 23, else TX stalls. */
    {
        DeviceState *uart =
            arbator_create_uart(serial_hd(0), 2,
                                qdev_get_gpio_in(rtl_gic_dev,
                                                 RTL_UART_GIC_IRQ));

        sysbus_mmio_map(SYS_BUS_DEVICE(uart), 0, desc->uart_base);
        ams->platform.uart_dev = uart;
    }

    /* Unimplemented stubs for DTS devices with no model (rtl.gmac0 is real). */
    for (size_t i = 0; i < ARRAY_SIZE(rtl_mmio_stubs); i++) {
        create_unimplemented_device(rtl_mmio_stubs[i].name,
                                    rtl_mmio_stubs[i].base,
                                    rtl_mmio_stubs[i].size);
    }

    /* 0xFF guard pad below the flash window: norsf_read dumps -4..+4. */
    {
        MemoryRegion *guard = g_new0(MemoryRegion, 1);
        memory_region_init_ram(guard, OBJECT(&ams->platform),
                               "rtl.flash-mmap-guard", 0x1000, &error_fatal);
        memset(memory_region_get_ram_ptr(guard), 0xFF, 0x1000);
        memory_region_add_subregion(get_system_memory(),
                                    RTL_FLASH_MM_BASE - 0x1000, guard);
    }

    if (ams->uboot_image) {
        gsize fsz = 0;
        g_autofree char *buf = NULL;
        GError *gerr = NULL;
        if (!g_file_get_contents(ams->uboot_image, &buf, &fsz, &gerr)) {
            error_report("Failed to read U-Boot image '%s': %s",
                         ams->uboot_image, gerr ? gerr->message : "unknown");
            exit(EXIT_FAILURE);
        }
        if (RTL_UBOOT_LOAD_PHYS + fsz > (uint64_t)desc->ram_size_mb * MiB) {
            error_report("U-Boot image too large for RAM");
            exit(EXIT_FAILURE);
        }
        physical_memory_write(RTL_UBOOT_LOAD_PHYS, buf, fsz);
        arbator_loaderparams.uboot_entry  = RTL_UBOOT_ENTRY;
        arbator_loaderparams.uboot_loaded = true;
        info_report("RTL: loaded U-Boot (%zu bytes) at phys 0x%" PRIx64,
                    fsz, (uint64_t)RTL_UBOOT_LOAD_PHYS);
    }

    if (!arbator_loaderparams.uboot_loaded) {
        error_report("tl-ac100-v6 requires the decompressed U-Boot image "
                     "via '-M arbator,uboot=<file>'");
        exit(EXIT_FAILURE);
    }
}
