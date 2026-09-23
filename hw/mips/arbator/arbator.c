/*
 * Arbator Platform Emulation - common MIPS machine glue
 * Shared by the ath79, Realtek and OCTEON init paths: platform
 * descriptors, CPU creation/reset, the platform device and the
 * "arbator" machine type.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "elf.h"
#include "hw/core/qdev.h"
#include "hw/core/boards.h"
#include "hw/core/clock.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "hw/char/serial-mm.h"
#include "target/mips/cpu.h"
#include "target/mips/cpu-qom.h"
#include "system/reset.h"
#include "system/address-spaces.h"
#include "system/physmem.h"
#include "system/memory.h"
#include CONFIG_DEVICES
#include "hw/arbator/arbator-boot.h"
#include "hw/arbator/arbator-urm.h"
#include "memory.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"

/* ==================== Platform descriptors ==================== */

/* --- TP-Link TL-AC100 v3.0 --- */
static const ArbatorFlashPartition tl_ac100_v3_parts[] = {
    { .name = "factoryBoot", .offset = 0x000000, .size = 0x030000,
      .read_only = true },
    { .name = "factoryInfo", .offset = 0x030000, .size = 0x008000,
      .read_only = false },
    { .name = "bootloader",  .offset = 0x040000, .size = 0x030000,
      .read_only = true },
    { .name = "tpHead",      .offset = 0x070000, .size = 0x000600,
      .read_only = true },
    { .name = "kernel",      .offset = 0x070600, .size = 0x0F4A00,
      .read_only = false },
    { .name = "rootfs",      .offset = 0x1C0000, .size = 0xAA0000,
      .read_only = false },
    { .name = "backup",      .offset = 0xC60000, .size = 0x310000,
      .read_only = false },
    { .name = "log",         .offset = 0xF70000, .size = 0x020000,
      .read_only = false },
};

static const uint8_t tl_ac100_v3_panel_ports[] = { 1, 2, 3, 4, 5 };

static const ArbatorMipsPlatformDesc platform_tl_ac100_v3 = {
    .base = {
        .name           = "tl-ac100-v3",
        .board_name     = "TL-AC100V3",
        .compatible     = "tplink,tl-ac100-v3",
        .vendor         = "TP-Link",
        .model          = "TL-AC100 v3.0",
        .soc_type       = SOC_QCA9561,
        .cpu_model      = "74Kf",
        .cpu_freq_hz    = 775000000,
        .ram_size_mb    = 128,
        .flash_size_mb  = 16,
        .partitions     = tl_ac100_v3_parts,
        .num_partitions = ARRAY_SIZE(tl_ac100_v3_parts),
        .kernel_load_addr = 0x80060000,
        .cmdline_extra  = "mtdparts=spi0.0:256k(u-boot)ro,1536k(kernel),"
                          "10880k(rootfs),3648k(backup),64k(art)ro "
                          "root=31:02 rootfstype=squashfs",
    },
    .switch_family    = ATH79_ETH_S17,
    .switch_mmio_base = 0,   /* accessed via GMAC0 MDIO, not direct MMIO */
    .num_ports        = 6,
    .cpu_port_id      = 0,
    .panel_ports     = tl_ac100_v3_panel_ports,
    .num_panel_ports = ARRAY_SIZE(tl_ac100_v3_panel_ports),
    .uart_base     = 0x18020000,
    .wifi_mmio_base = 0x18100000,
    .wifi_mmio_size = 0x20000,
    .i2c_sda_gpio = 15,
    .i2c_scl_gpio = 14,
};

/* --- TP-Link TL-R470T+ v6 --- */
static const ArbatorFlashPartition tl_r470tp_v6_parts[] = {
    { .name = "u-boot",   .offset = 0x000000, .size = 0x020000,
      .read_only = true },
    { .name = "firmware", .offset = 0x020000, .size = 0x3D0000,
      .read_only = false },
    { .name = "config",   .offset = 0x3F0000, .size = 0x010000,
      .read_only = false },
};

static const uint8_t tl_r470tp_v6_panel_ports[] = { 1, 2, 3, 4, 5 };

static const ArbatorMipsPlatformDesc platform_tl_r470tp_v6 = {
    .base = {
        .name           = "tl-r470tp-v6",
        .compatible     = "tplink,tl-r470tp-v6",
        .vendor         = "TP-Link",
        .model          = "TL-R470T+ v6",
        .soc_type       = SOC_QCA9533,
        .cpu_model      = "24Kf",
        .cpu_freq_hz    = 650000000,
        .ram_size_mb    = 64,
        .flash_size_mb  = 4,
        .partitions     = tl_r470tp_v6_parts,
        .num_partitions = ARRAY_SIZE(tl_r470tp_v6_parts),
        .kernel_load_addr = 0x80060000,
    },
    .switch_family    = ATH79_ETH_AR8229,
    .switch_mmio_base = 0x00000000,
    .num_ports        = 6,
    .cpu_port_id      = 0,
    .panel_ports     = tl_r470tp_v6_panel_ports,
    .num_panel_ports = ARRAY_SIZE(tl_r470tp_v6_panel_ports),
    .uart_base     = 0x18020000,
};

/* --- TP-Link TL-AC100 v6 (Realtek RTL8198D); init path in rtl.c --- */

/* The guest kernel hardcodes its own mtd layout (ignoring U-Boot's) and
 * boots rootfs from /dev/mtdblock7, so this table must match it. */
static const ArbatorFlashPartition tl_ac100_v6_parts[] = {
    { .name = "boot",   .offset = 0x000000, .size = 0x040000,
      .read_only = true },
    { .name = "env",    .offset = 0x040000, .size = 0x002000,
      .read_only = false },
    { .name = "env2",   .offset = 0x042000, .size = 0x002000,
      .read_only = false },
    { .name = "config", .offset = 0x044000, .size = 0x03C000,
      .read_only = false },
    { .name = "k0",     .offset = 0x080000, .size = 0x300000,
      .read_only = true },
    { .name = "r0",     .offset = 0x380000, .size = 0xC80000,
      .read_only = true },
};

/* panel_ports[k] is the switch port carrying panel port k + 1. */
static const uint8_t tl_ac100_v6_panel_ports[] = {
    7,   /* port1 -> eth0.9 */
    0,   /* port2 -> eth0.5 */
    1,   /* port3 -> eth0.4 */
    2,   /* port4 -> eth0.3 */
    3,   /* port5 -> eth0.2 */
};

static const ArbatorMipsPlatformDesc platform_tl_ac100_v6 = {
    .base = {
        .name           = "tl-ac100-v6",
        .compatible     = "tplink,tl-ac100-v6",
        .vendor         = "TP-Link",
        .model          = "TL-AC100 v6.0",
        .soc_type       = SOC_RTL8198D,
        /* RTL8198D is a MIPS interAptiv (MIPS32r2) core.  QEMU's "I7200"
         * model is MIPS32R6+NanoMIPS and raises a reserved instruction on
         * U-Boot's R2 code, so use "34Kf" (MIPS32r2 + DSP). */
        .cpu_model      = "34Kf",
        /* Real CPU is 900 MHz; the CP0 Count timer runs at cpuclk * CCRes
         * (34Kf: 2) = 1800 MHz, which matches the timebase U-Boot's
         * get_timer() assumes (1e6*freq/2), so its autoboot countdown runs
         * at 1 s/digit instead of ~9x slow. */
        .cpu_freq_hz    = 900000000,
        /* SiP DRAM is 256 MiB, which keeps the GIC and the peripherals
         * (>0x10000000) clear of RAM so their MMIO is reachable.  U-Boot
         * loads the kernel at phys 0x14080000, above that DRAM window. */
        .ram_size_mb    = 256,
        .flash_size_mb  = 16,
        .partitions     = tl_ac100_v6_parts,
        .num_partitions = ARRAY_SIZE(tl_ac100_v6_parts),
        .kernel_load_addr = 0x80010000,
        .cmdline_extra  = "console=ttyS0,115200",
    },
    /* RTL8198D has the internal Realtek RTL9607C switch; num_ports covers
     * the physical ports the kernel's dev_port_mapping refers to (0-9).
     * cpu_port_id is the GMAC0 CPU port: physical port 5 never appears in
     * the boot-log tx_portmask table (0,1,2,3,6,7,8,9 do). */
    .switch_family    = ATH79_ETH_S17,
    .switch_mmio_base = 0,
    .num_ports        = 10,
    .cpu_port_id      = 5,
    .panel_ports     = tl_ac100_v6_panel_ports,
    .num_panel_ports = ARRAY_SIZE(tl_ac100_v6_panel_ports),
    .uart_base     = 0x18002000,
};

/* --- H3C MiniGR1B0 (MiniGR60 -> "h3c-mini-m60") --- */

/* Cavium OCTEON CN30xx-class MIPS64 network SoC (5-port GbE), 256 MiB
 * DDR3, 16 MiB parallel NOR.  The NOR is statically mapped at the MIPS
 * reset vector 0x1FC00000 (kseg1 0xBFC00000), so unlike the ath79 parts
 * no dynamic SPI XIP boot-alias is needed (see octeon.c). */
static const ArbatorFlashPartition h3c_mini_m60_parts[] = {
    { .name = "uboot",  .offset = 0x000000, .size = 0x0E0000,
      .read_only = true },
    { .name = "kernel", .offset = 0x0E0000, .size = 0x290000,
      .read_only = false },
    { .name = "rootfs", .offset = 0x370000, .size = 0xC90000,
      .read_only = false },
};

static const ArbatorMipsPlatformDesc platform_h3c_mini_m60 = {
    .base = {
        .name           = "h3c-mini-m60",
        .compatible     = "h3c,mini-gr60",
        .vendor         = "H3C",
        .model          = "MiniGR1B0 (MiniGR60)",
        .soc_type       = SOC_OCTEON_CN30XX,
        /* Octeon71XX: Octeon68XX plus the CN71xx PRId family and the
         * ULRI/CU2 capability bits the H3C firmware expects. */
        .cpu_model      = "Octeon71XX",
        .cpu_freq_hz    = 800000000,
        .ram_size_mb    = 256,
        .flash_size_mb  = 16,
        .partitions     = h3c_mini_m60_parts,
        .num_partitions = ARRAY_SIZE(h3c_mini_m60_parts),
        .kernel_load_addr = 0xFFFFFFFF80100000, /* MIPS64 kseg0 placeholder */
        .default_cmdline = "loglevel=3 console=ttyS0,115200 "
                           "root=/dev/mtdblock7 rootfstype=squashfs",
        /* H3C factory parameters parsed by analyze_kernel_arg() and the mtdparts
         * table expected by divide_kernel_rootfs(). */
        .cmdline_extra   = "kernel_arg_ver=2 productname=M60 "
                           "HW_VER=MiniGR1B0V100D012 HW_BOT_VER=MiniGR1B0V100R010 "
                           "MAC_ADDR=0c:1d:c0:00:11:22",
        .bootargs_extra  = "mtdparts=s25fl010:384k(boot0),256k(boot),"
                           "64k(manu-data),64k(ART),64k(exp-save),"
                           "64k(boot-ker-com),13440k(kernel-rootfs),2048k(jffs2),"
                           "16384k(tail)",
    },
    .uart_base     = 0x0001180000000800, /* MIO_UART0 (16550, regshift=3) */
};

/* Octeon BIST seed and mask-BootROM entry addresses. */
#define OCT_CACHEERR_SEED     0x7f7f0000000000ULL
#define OCT_STAGE1_STUB_VA    0xffffffffc1000000ULL
#define OCT_STAGE1_LOADER_VA  0xffffffffc0000000ULL

/* ========== Shared loader parameters + CPU reset handler ========== */
static void arbator_mips_mt_config(MIPSCPU *cpu);

static void arbator_cpu_reset(void *opaque)
{
    MIPSCPU *cpu = opaque;
    CPUMIPSState *env = &cpu->env;
    CPUState *cs = CPU(cpu);
    ArbatorLoaderParams *lp = &ARBATOR_MACHINE(qdev_get_machine())->loader;

    cpu_reset(cs);

    /* Octeon firmware BIST checks CP0 CacheErr bits [55:40] == 0x7f7f; seed
     * the post-BIST value. */
    if (env->insn_flags & INSN_OCTEON) {
        env->CP0_CacheErr = OCT_CACHEERR_SEED;
    }

    /* Advertise the configured VPE/TC count to the kernel via MVPConf0. */
    arbator_mips_mt_config(cpu);

    if (cs->cpu_index == 0) {
        if (lp->uboot_loaded) {
            env->CP0_Status &= ~((1 << CP0St_BEV) | (1 << CP0St_ERL));
            env->active_tc.PC = (target_ulong)lp->uboot_entry;
            return;
        }

        if (lp->kernel_loaded) {
            env->CP0_Status &= ~((1 << CP0St_BEV) | (1 << CP0St_ERL));
            env->active_tc.PC = (target_ulong)lp->kernel_entry;

            /* UHI boot protocol: a0=2, a1=argc, a2=argv, a3=envp */
            env->active_tc.gpr[4] = lp->fw_arg0;
            env->active_tc.gpr[5] = lp->fw_arg1;
            env->active_tc.gpr[6] = lp->fw_arg2;
            env->active_tc.gpr[7] = lp->fw_arg3;

            /* Required: the "neither uboot nor -kernel" fallback below
             * would otherwise overwrite the entry with the stage-1 PC. */
            return;
        }

        if (env->insn_flags & INSN_OCTEON) {
            /* The mask BootROM stages the stage-1 stub and stage-1.5 loader
             * into win1 (phys 0x01000000), sets a0 to the loader entry and
             * jumps to the stub, which ends with `jr a0`. */
            env->active_tc.PC = OCT_STAGE1_STUB_VA;
            env->active_tc.gpr[4] = OCT_STAGE1_LOADER_VA;
            env->CP0_Status &= ~(1 << CP0St_BEV);
        }
    }

    /* SMP on OCTEON: the CPU model carries no ASE_MT, so generic MIPS
     * reset does not freeze secondary cores.  The guest bring-up is a
     * pure software handshake (octeon_processor_boot/sp/gp consumed in
     * octeon_spin_wait_boot), so secondaries are started directly at the
     * guest's own hotplug entry. */
    if ((env->insn_flags & INSN_OCTEON) && cs->cpu_index != 0) {
        info_report("Octeon: secondary core %d reset (-> octeon_hotplug_entry)",
                    cs->cpu_index);
        if (cs->cpu_index == 1) {
            /* octeon_hotplug_entry is the complete secondary bootstrap here:
             * TLB/cache/CP0 prologue, then octeon_spin_wait_boot, which waits
             * for octeon_processor_boot == coreid, loads gp/sp from the
             * handshake globals and jumps to smp_bootstrap.
             *
             * The main core releases CPU1 by writing cvmx_boot_vector[1]
             * (phys 0x820) and raising a CIU NMI (phys 0x1070000000718, see
             * oct_ciu_write); the NMI hook unhalts the core.
             *
             * HWREna bit 0 must be set: the entry reads the core id with
             * `rdhwr v0,$0` and no firmware ran to enable it (EXCP_RI). */
            env->CP0_HWREna |= 1;
            env->active_tc.PC = OCT_H3C_PTR;
            /* rr/MTTCG: cpu_can_run does not gate on halted, so the core
             * simply spins in octeon_spin_wait_boot. */
            cs->halted = 0;
            env->active_tc.CP0_TCHalt = 0;
        } else {
            /* cores 2+ were not wired up; leave them halted. */
            cs->halted = 1;
            env->active_tc.CP0_TCHalt = 1;
        }
    }
}

/* Set MVPConf0 so the kernel detects the correct number of VPEs.  Called
 * from the per-CPU reset handler (see malta_mips_config()). */
static void arbator_mips_mt_config(MIPSCPU *cpu)
{
    MachineState *ms = MACHINE(qdev_get_machine());
    unsigned int smp_cpus = ms->smp.cpus;
    CPUMIPSState *env = &cpu->env;

    if (ase_mt_available(env)) {
        cpu->mvp->CP0_MVPConf0 = deposit32(cpu->mvp->CP0_MVPConf0,
                                           CP0MVPC0_PTC, 8,
                                           smp_cpus - 1);
        cpu->mvp->CP0_MVPConf0 = deposit32(cpu->mvp->CP0_MVPConf0,
                                           CP0MVPC0_PVPE, 4, smp_cpus - 1);
    }
}

MIPSCPU *arbator_create_cpu(MachineState *machine,
                            const ArbatorPlatformDesc *desc)
{
    const char *cpu_type = machine->cpu_type;
    g_autofree char *default_cpu_type = NULL;
    MIPSCPU *boot_cpu = NULL;

    if (!cpu_type) {
        default_cpu_type = g_strdup_printf("%s" MIPS_CPU_TYPE_SUFFIX,
                                           desc->cpu_model);
        cpu_type = default_cpu_type;
    }

    Clock *cpuclk = clock_new(OBJECT(machine), "cpu-clk");
    clock_set_hz(cpuclk, desc->cpu_freq_hz);

    /* MIPS MT: each CPU object is one VPE; with -smp N the kernel's SMVP
     * bring-up starts the extra VPEs.  CPU 0 doubles as the boot VPE. */
    for (int i = 0; i < machine->smp.cpus; i++) {
        MIPSCPU *cpu = mips_cpu_create_with_clock(cpu_type, cpuclk,
                                                  TARGET_BIG_ENDIAN);
        cpu_mips_irq_init_cpu(cpu);
        cpu_mips_clock_init(cpu);
        qemu_register_reset(arbator_cpu_reset, cpu);
        if (i == 0) {
            boot_cpu = cpu;
        }
    }

    return boot_cpu;
}

void arbator_boot_write(hwaddr pa, const void *buf, size_t len)
{
    physical_memory_write(pa, buf, len);
    arbator_urm_mark(pa, len);
}

/* ==================== Shared machine helpers ==================== */
void arbator_machine_prepare(ArbatorMachineCtx *ctx)
{
    MachineState *machine = ctx->machine;
    ArbatorMachineState *ams = ARBATOR_MACHINE(machine);

    ctx->cpu = arbator_create_cpu(machine, ctx->desc);

    object_initialize_child(OBJECT(machine), "platform", &ams->platform,
                            TYPE_ARBATOR_PLATFORM);
    ams->platform.desc = ctx->desc;
    qdev_realize(DEVICE(&ams->platform), NULL, &error_fatal);

    if (!machine->ram) {
        machine->ram = g_new0(MemoryRegion, 1);
        memory_region_init_ram(machine->ram, OBJECT(&ams->platform),
                               "arbator.ram",
                               (uint64_t)ctx->desc->ram_size_mb * MiB,
                               &error_fatal);
    }
}

ArbatorKernelFormat arbator_load_kernel(MachineState *ms,
                                        const ArbatorPlatformDesc *desc,
                                        uint64_t *entry, uint64_t *load_end)
{
    const char *k = ms->kernel_filename;
    uint64_t ep = 0, low = 0, high = 0;
    hwaddr load_addr = 0, kaddr_phys;
    int is_linux = 0;
    long size;

    if (!k) {
        return ARBATOR_KERNEL_NONE;
    }

    /* ELF: kseg0 virtual addresses are translated to physical. */
    size = load_elf(k, NULL, cpu_mips_kseg0_to_phys, NULL, &ep, &low, &high,
                    NULL, ELFDATANONE, EM_MIPS, 1, 0);
    if (size > 0) {
        *entry = ep;
        *load_end = high;
        info_report("Loaded ELF kernel: entry=0x%" PRIx64, ep);
        return ARBATOR_KERNEL_ELF;
    }

    size = load_uimage(k, &ep, &load_addr, &is_linux, NULL, NULL);
    if (size > 0) {
        *entry = ep;
        *load_end = load_addr + size;
        info_report("Loaded uImage kernel: load=0x%" HWADDR_PRIx
                    ", entry=0x%" HWADDR_PRIx ", size=%ld, is_linux=%d",
                    load_addr, ep, size, is_linux);
        return ARBATOR_KERNEL_UIMAGE;
    }

    /* Raw binary: the descriptor gives the kseg0 virtual load address while
     * load_image_targphys() needs the physical one; the CPU entry point
     * stays in kseg0 virtual space. */
    kaddr_phys = cpu_mips_kseg0_to_phys(NULL, desc->kernel_load_addr);
    size = load_image_targphys(k, kaddr_phys,
                               kaddr_phys < ms->ram_size
                               ? ms->ram_size - kaddr_phys : 0,
                               &error_fatal);
    if (size > 0) {
        *entry = desc->kernel_load_addr;
        *load_end = kaddr_phys + size;
        info_report("Loaded raw binary kernel at phys 0x%" HWADDR_PRIx
                    " (virt 0x%" HWADDR_PRIx ")",
                    kaddr_phys, desc->kernel_load_addr);
        return ARBATOR_KERNEL_RAW;
    }

    return ARBATOR_KERNEL_NONE;
}

/* Create and realize a serial-mm UART.  The returned device is owned by the
 * QOM/sysbus tree; the caller maps its MMIO region 0 and may keep the pointer
 * for later wiring. */
DeviceState *arbator_create_uart(Chardev *chr, unsigned regshift, qemu_irq irq)
{
    DeviceState *uart = qdev_new(TYPE_SERIAL_MM);

    qdev_prop_set_uint8(uart, "regshift", regshift);
    if (chr) {
        qdev_prop_set_chr(uart, "chardev", chr);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(uart), &error_fatal);
    if (irq) {
        sysbus_connect_irq(SYS_BUS_DEVICE(uart), 0, irq);
    }

    return uart;
}

void arbator_map_alias(Object *owner, const char *name, MemoryRegion *alias,
                       MemoryRegion *src, hwaddr src_offset, hwaddr size,
                       hwaddr base)
{
    memory_region_init_alias(alias, owner, name, src, src_offset, size);
    memory_region_add_subregion(get_system_memory(), base, alias);
}

/* ==================== Platform device realize ==================== */
static void arbator_platform_realize(DeviceState *dev, Error **errp)
{
    ArbatorPlatformState *s = ARBATOR_PLATFORM(dev);
    const ArbatorPlatformDesc *desc = s->desc;

    if (!desc) {
        error_setg(errp, "Platform descriptor is not set");
        return;
    }

    /* Flash/SPI state is owned by the per-SoC init path; this shared
     * realize only reports the board. */

    info_report("Arbator platform initialized: %s %s",
                desc->vendor, desc->model);
    info_report("  SoC: %s @ %" PRIu64 " MHz, RAM: %" PRIu64 " MB, "
                "Flash: %" PRIu32 " MB",
                desc->cpu_model,
                desc->cpu_freq_hz / 1000000,
                desc->ram_size_mb,
                desc->flash_size_mb);
}

/* ==================== Resettable interface ==================== */
static void arbator_platform_reset_hold(Object *obj, ResetType type)
{
    ArbatorPlatformState *s = ARBATOR_PLATFORM(obj);

    s->gpio_oe  = 0;
    s->gpio_out = 0;
    s->gpio_in  = 0;
}

/* ==================== QOM class definition ==================== */
static void arbator_platform_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = arbator_platform_realize;
    rc->phases.hold = arbator_platform_reset_hold;
}

static const TypeInfo arbator_platform_type_info = {
    .name          = TYPE_ARBATOR_PLATFORM,
    .parent        = TYPE_DEVICE,
    .instance_size = sizeof(ArbatorPlatformState),
    .class_init    = arbator_platform_class_init,
};

/* ============ QEMU Machine Type: "arbator" ============ */

static void arbator_machine_init(MachineState *machine)
{
    ArbatorMachineState *ams = ARBATOR_MACHINE(machine);
    const ArbatorPlatformDesc *desc = arbator_platform_require(ams->model);
    uint64_t ram_bytes = (uint64_t)desc->ram_size_mb * MiB;

    if (ams->urm && !arbator_urm_enable()) {
        error_report("URM requested, but this QEMU build has no "
                     "CONFIG_ARBATOR_URM support");
        exit(EXIT_FAILURE);
    }

    /* RAM size is fixed by the selected board descriptor; -m is only
     * accepted when it matches, otherwise the guest memory map would not
     * match the hardware the model describes. */
    if (machine->ram_size != 0 && machine->ram_size != ram_bytes) {
        error_report("arbator: model '%s' requires %" PRIu64 " MB RAM, "
                     "-m requested %" PRIu64 " MB",
                     desc->name, ram_bytes / MiB, machine->ram_size / MiB);
        exit(EXIT_FAILURE);
    }
    machine->ram_size = ram_bytes;
    if (!machine->maxram_size) {
        machine->maxram_size = ram_bytes;
    }

    /* Dispatch to the per-vendor init path; only the call sequence
     * differs, and every vendor fills ctx->cpu via arbator_create_cpu(). */
    if ((desc->soc_type & 0xFFFF0000U) == SOC_VENDOR_REALTEK) {
        ArbatorMachineCtx ctx = { .machine = machine, .desc = desc };
        arbator_rtl_machine_init(&ctx);
        return;
    }

    if ((desc->soc_type & 0xFFFF0000U) == SOC_VENDOR_OCTEON) {
#ifdef CONFIG_FDT
        ArbatorMachineCtx ctx = { .machine = machine, .desc = desc };
        arbator_octeon_machine_init(&ctx);
        return;
#else
        error_report("arbator: model '%s' requires libfdt support",
                     desc->name);
        exit(EXIT_FAILURE);
#endif
    }

    /* All other vendors (Atheros ath79 family). */
    {
        ArbatorMachineCtx ctx = { .machine = machine, .desc = desc };
        arbator_ath79_machine_init(&ctx);
    }
}

static bool arbator_get_use_bootloader(Object *obj, Error **errp)
{
    ArbatorMachineState *ams = ARBATOR_MACHINE(obj);
    return ams->use_bootloader;
}

static void arbator_set_use_bootloader(Object *obj, bool value, Error **errp)
{
    ArbatorMachineState *ams = ARBATOR_MACHINE(obj);
    ams->use_bootloader = value;
}

static bool arbator_get_urm(Object *obj, Error **errp)
{
    ArbatorMachineState *ams = ARBATOR_MACHINE(obj);
    return ams->urm;
}

static void arbator_set_urm(Object *obj, bool value, Error **errp)
{
    ArbatorMachineState *ams = ARBATOR_MACHINE(obj);
    ams->urm = value;
}

static void arbator_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Arbator - a router board emulator";
    mc->init = arbator_machine_init;
    mc->max_cpus = 2;
    mc->min_cpus = 1;
    mc->default_cpus = 1;
    /* Board RAM size is applied after the model descriptor is known. */
    mc->default_ram_size = 0;
    mc->default_ram_id = "arbator.ram";

    arbator_platform_add_str_property(oc, "model",
                                      offsetof(ArbatorMachineState, model),
                                      "Platform model name");
    arbator_platform_add_str_property(oc, "cmdline",
                                      offsetof(ArbatorMachineState, cmdline),
                                      "Kernel command line (Octeon)");
    arbator_platform_add_str_property(oc, "flash",
                                      offsetof(ArbatorMachineState,
                                               flash_image),
                                      "Flash image file to load");

    object_class_property_add_bool(oc, "use-bootloader",
                                   arbator_get_use_bootloader,
                                   arbator_set_use_bootloader);
    object_class_property_set_description(oc, "use-bootloader",
                                          "Boot the on-flash bootloader "
                                          "instead of the flash kernel "
                                          "(Octeon; default false)");

    arbator_platform_add_str_property(oc, "uboot",
                                      offsetof(ArbatorMachineState,
                                               uboot_image),
                                      "Decompressed U-Boot image (RTL SoCs)");

    object_class_property_add_bool(oc, "urm",
                                   arbator_get_urm,
                                   arbator_set_urm);
    object_class_property_set_description(oc, "urm",
                                          "Enable the unwritten-read monitor "
                                          "(requires a URM-enabled build)");

    arbator_net_add_port_properties(oc,
                                    offsetof(ArbatorMachineState, net_ports));
}

static const TypeInfo arbator_machine_type_info = {
    .name          = TYPE_ARBATOR_MACHINE,
    .parent        = TYPE_MACHINE,
    .class_init    = arbator_machine_class_init,
    .instance_size = sizeof(ArbatorMachineState),
};

static void arbator_register_types(void)
{
    type_register_static(&arbator_platform_type_info);
    type_register_static(&arbator_machine_type_info);

    arbator_platform_register(&platform_tl_ac100_v3.base);
    arbator_platform_register(&platform_tl_r470tp_v6.base);
    arbator_platform_register(&platform_tl_ac100_v6.base);
    arbator_platform_register(&platform_h3c_mini_m60.base);
}

type_init(arbator_register_types);
