/*
 * TP-Link TL-R5408PB-AC router board.
 *
 * The board is built around an EcoNet EN7562CT.  That part belongs to the
 * EN7523 SoC family and the vendor kernel drives it with the same
 * compatible strings and register layouts, so it is modelled as an EN7523
 * (platform descriptor soc_type SOC_EN7523): same memory map, interrupt
 * wiring, switch and Ethernet blocks.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/datadir.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/arm/boot.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/econet_i2c_slave.h"
#include "system/address-spaces.h"
#include "system/device_tree.h"
#include "system/memory.h"
#include "system/system.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "en7523-soc.h"
#include "arbator-arm.h"

/*
 * The vendor kernel parses a bare "earlycon" through the generic DT early
 * console hook, which is what sets up the EcoNet UART console.
 */
#define EN7523_DEFAULT_CMDLINE "console=ttyS0,115200n8 earlycon"

/* SPI NOR part fitted on the board. */
#define TL_R5408PB_FLASH_MODEL "xm25qh256c"

/* Reference clock of the ARM generic timer. */
#define EN7523_CNTFRQ_HZ       25000000

/* I2C population of the board: PSE controllers and their host bridge. */
static const uint8_t tl_r5408pb_ac_i2c_addrs[] = {
    0x20, 0x21, 0x22, 0x23, 0x60,
};

static const ArbatorArmBoardDesc platform_tl_r5408pb_ac = {
    .desc = {
        .name           = "tl-r5408pb-ac",
        .compatible     = "tplink,tl-r5408pb-ac",
        .vendor         = "TP-Link",
        .model          = "TL-R5408PB-AC",

        .soc_type       = SOC_EN7523,
        .cpu_model      = ARM_CPU_TYPE_NAME("cortex-a15"),

        .kernel_load_addr = 0x80088000,
    },

    /* Only the boot CPU is modelled ("-smp 1"). */
    .max_cpus       = 1,
};

static void tl_r5408pb_ac_create_cpus(MachineState *ms)
{
    for (int i = 0; i < ms->smp.cpus; i++) {
        Object *cpuobj = object_new(ms->cpu_type);

        /* The kernel boots at EL2 and PSCI is provided via SMC. */
        object_property_set_bool(cpuobj, "has_el3", false, &error_fatal);
        object_property_set_uint(cpuobj, "cntfrq", EN7523_CNTFRQ_HZ,
                                 &error_fatal);
        qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);
    }
}

/* Wire the CPUs to the interrupt and timer lines of the SoC. */
static void tl_r5408pb_ac_connect_cpus(MachineState *ms, DeviceState *soc)
{
    DeviceState *gic = en7523_soc_gic(EN7523_SOC(soc));

    for (int i = 0; i < ms->smp.cpus; i++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(i));

        sysbus_connect_irq(SYS_BUS_DEVICE(gic), i,
                           qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(gic), i + ms->smp.cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));

        for (int t = 0; t < 4; t++) {
            qdev_connect_gpio_out(cpudev, t,
                                  qdev_get_gpio_in_named(soc, "cpu-timer",
                                                         i * 4 + t));
        }
        qdev_connect_gpio_out_named(cpudev, "gicv3-maintenance-interrupt",
                                    0, qdev_get_gpio_in_named(soc,
                                                              "cpu-maint", i));
    }
}

/* Attach the board's I2C slaves to the SoC bus. */
static void tl_r5408pb_ac_create_i2c_slaves(DeviceState *soc)
{
    I2CBus *bus = en7523_soc_i2c_bus(EN7523_SOC(soc));

    for (size_t i = 0; i < ARRAY_SIZE(tl_r5408pb_ac_i2c_addrs); i++) {
        i2c_slave_create_simple(bus, TYPE_ECONET_I2C_SLAVE,
                                tl_r5408pb_ac_i2c_addrs[i]);
    }
}

static void tl_r5408pb_ac_load_dtb(MachineState *ms)
{
    char *path;

    if (ms->dtb) {
        return;
    }

    path = qemu_find_file(QEMU_FILE_TYPE_DTB, "tl-r5408pb-ac.dtb");
    if (!path) {
        error_report("tl-r5408pb-ac: device tree not found, use -dtb");
        exit(EXIT_FAILURE);
    }
    ms->dtb = path;
}

/*
 * arm_load_kernel() puts a raw 32-bit Image at loader_start + 0x10000 and
 * takes loader_start as the base of the /memory node it generates.  The
 * kernel is linked at DRAM base + TEXT_OFFSET, so loader_start ends up
 * below the real DRAM base and the memory node has to be corrected.
 */
static void tl_r5408pb_ac_fixup_dtb(const struct arm_boot_info *info, void *fdt)
{
    Error *err = NULL;
    g_auto(GStrv) paths = qemu_fdt_node_unit_path(fdt, "memory", &err);
    const char *path = NULL;

    if (err) {
        error_report("tl-r5408pb-ac: cannot find memory node: %s",
                     error_get_pretty(err));
        error_free(err);
        exit(EXIT_FAILURE);
    }
    for (char **p = paths; p && *p; p++) {
        if (g_str_has_prefix(*p, "/memory")) {
            path = *p;
            break;
        }
    }
    if (!path ||
        qemu_fdt_setprop_sized_cells(fdt, path, "reg",
                                     1, (uint64_t)EN7523_RAM_BASE,
                                     1, (uint64_t)info->ram_size) < 0) {
        error_report("tl-r5408pb-ac: cannot fix up memory node");
        exit(EXIT_FAILURE);
    }
}

static void tl_r5408pb_ac_boot(MachineState *ms,
                               const ArbatorPlatformDesc *desc)
{
    ArbatorArmMachineState *ams = ARBATOR_ARM_MACHINE(ms);
    struct arm_boot_info *binfo = &ams->binfo;

    memset(binfo, 0, sizeof(*binfo));
    binfo->ram_size = ms->ram_size;
    /* The kernel Image must be loaded at DRAM base + TEXT_OFFSET. */
    binfo->loader_start = desc->kernel_load_addr - 0x10000;
    binfo->psci_conduit = QEMU_PSCI_CONDUIT_SMC;
    binfo->modify_dtb = tl_r5408pb_ac_fixup_dtb;
    arm_load_kernel(ARM_CPU(first_cpu), ms, binfo);
}

void arbator_arm_board_init(ArbatorArmCtx *ctx)
{
    MachineState *ms = ctx->machine;
    ArbatorArmMachineState *ams = ARBATOR_ARM_MACHINE(ms);
    DeviceState *soc;

    if (!ms->kernel_filename) {
        error_report("%s: -kernel is required", ctx->desc->name);
        exit(EXIT_FAILURE);
    }

    memory_region_add_subregion(get_system_memory(), EN7523_RAM_BASE,
                                ms->ram);

    /* The GIC and the CPU interface need the CPU objects to exist already. */
    tl_r5408pb_ac_create_cpus(ms);

    soc = qdev_new(TYPE_EN7523_SOC);
    qdev_prop_set_uint32(soc, "num-cpus", ms->smp.cpus);
    if (ams->flash_image) {
        qdev_prop_set_string(soc, "flash", ams->flash_image);
        qdev_prop_set_string(soc, "flash-model", TL_R5408PB_FLASH_MODEL);
    }
    en7523_soc_set_net_ports(EN7523_SOC(soc), &ams->net_ports);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(soc), &error_fatal);

    tl_r5408pb_ac_connect_cpus(ms, soc);
    tl_r5408pb_ac_create_i2c_slaves(soc);

    if (!ms->kernel_cmdline || !*ms->kernel_cmdline) {
        g_free(ms->kernel_cmdline);
        ms->kernel_cmdline = g_strdup(EN7523_DEFAULT_CMDLINE);
    }

    tl_r5408pb_ac_load_dtb(ms);
    tl_r5408pb_ac_boot(ms, ctx->desc);
}

static void arbator_tl_r5408pb_ac_register(void)
{
    arbator_platform_register(&platform_tl_r5408pb_ac.desc);
}

type_init(arbator_tl_r5408pb_ac_register);
