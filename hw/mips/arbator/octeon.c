/*
 * Arbator platform: Cavium OCTEON (H3C MiniGR1B0 / CN30xx, MIPS64) init path.
 * Boot sources: staged loader (uboot=), -kernel (UHI), or the flash kernel
 * partition; the CFE itself runs from NOR at phys 0x1FC00000 (kseg1).
 * Hardware: no SPI-flash XIP, the mask BootROM stages into L2-as-RAM.
 * Requires TARGET_MIPS64 (Octeon71XX CPU model).
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/boards.h"
#include "hw/core/sysbus.h"
#include "hw/core/loader.h"
#include "hw/misc/unimp.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/octeon_spi.h"
#include "chardev/char.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/memory.h"
#include "system/address-spaces.h"
#include "system/block-backend-global-state.h"
#include "qemu/timer.h"
#include "target/mips/cpu.h"
#include "target/mips/cpu-qom.h"
#include "exec/breakpoint.h"
#include CONFIG_DEVICES
#include "hw/arbator/arbator-boot.h"
#include "hw/arbator/arbator-urm.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"

#include <libfdt.h>

/* Single SoC instance.  chip_id defaults to the CN63 L2 identity (crip=3). */
OcteonSoCState octeon_soc = {
    .csr.chip_id = (uint64_t)3u << 32,
};

/* MIPS reset vector / fixed boot-bus window (kseg1); the CFE runs from parallel NOR here. */
#define OCTEON_NOR_BASE   0x1FC00000
#define OCTEON_NOR_SIZE   (16 * MiB)

/* MIO_UART0 = MIO + 0x800, 16550 regs 8-byte spaced; U-Boot putc uses the high-speed THR (+0x40). */
#define OCTEON_UART0_BASE   (OCTEON_MIO_BASE + 0x800ULL)
#define OCTEON_UART_HTX     (OCTEON_UART0_BASE + 0x40ULL)

/* SPI boot-flash (cavium,octeon-3010-spi): CFG +0x00, STS +0x08 (bit0=0 done), LEN
 * +0x10 (count|0x10000 triggers), DAT +0x80..+0xc8 (1 flash byte per 8-byte cell). */
#define OCTEON_FLASHWIN_BASE 0x0001070000001000ULL
#define OCTEON_FLASHWIN_SIZE OCTEON_SPI_MMIO_SIZE

void arbator_octeon_machine_init(ArbatorMachineCtx *ctx)
{
    MachineState *machine = ctx->machine;
    const ArbatorPlatformDesc *desc = ctx->desc;
    ArbatorMachineState *ams = ARBATOR_MACHINE(machine);

    uint64_t ram_bytes = (uint64_t)desc->ram_size_mb * MiB;

    arbator_machine_prepare(ctx);
    octeon_soc.cpu = ctx->cpu;

    /* The Octeon boards have no switch model, hence no panel ports. */
    arbator_net_bind(&ams->net_ports, NULL, 0, &error_fatal);

    /* RAM: DDR phys 0, L2C CAR 0x01000000 (shadows DDR until disidxalias clears), L2 scratch. */
    {
        MemoryRegion *ram = machine->ram;
        /* DDR reads 0 from reset; firmware skips WLEVEL/RLEVEL training (c0005028-VALID path). */
        octeon_soc.ddr_ram = ram;
        octeon_soc.ddr_size = ram_bytes;
        octeon_soc.ddr_gate_open = false;
        memory_region_add_subregion(get_system_memory(), 0, ram);
        memory_region_set_enabled(ram, true);

        /* DDR1 (0x20000000) mirrors low DDR0 only at mem == 256MB; else the real remainder. */
        {
            uint64_t ddr1_off, ddr1_size;
            const char *ddr1_kind;
            if (ram_bytes > 256ULL * MiB) {
                ddr1_off  = 256ULL * MiB;
                ddr1_size = ram_bytes - 256ULL * MiB;
                ddr1_kind = "real memory (mem-256MB), not a mirror";
            } else {
                ddr1_off  = 0;
                ddr1_size = ram_bytes;
                ddr1_kind = "mirrors low-window DDR0";
            }
            MemoryRegion *ddr1 = g_new0(MemoryRegion, 1);
            arbator_map_alias(OBJECT(&ams->platform), "arbator.octeon-ddr1",
                              ddr1, ram, ddr1_off, ddr1_size, 0x20000000ULL);
            info_report("Octeon: DDR1 window at phys 0x20000000 (%" PRIu64
                        " MB, %s)", ddr1_size >> 20, ddr1_kind);
        }

        arbator_urm_add_region("ddr", 0, MIN(ram_bytes, 256ULL * MiB), 4);
        if (ram_bytes > 256ULL * MiB) {
            arbator_urm_add_region("ddr1", 256ULL * MiB,
                                   ram_bytes - 256ULL * MiB, 4);
        } else {
            arbator_urm_add_region_alias("ddr1", "ddr", 0x20000000ULL,
                                         ram_bytes);
        }

        /* Boot Bus LOCAL window: [0x10000000,0x20000000) is Boot Bus, not DDR;
         * the 0x10000000 and 0x1fc00000 windows alias one 2MB buffer. */
        octeon_soc.bootloc_ram = g_new0(MemoryRegion, 1);
        memory_region_init_ram(octeon_soc.bootloc_ram, OBJECT(&ams->platform),
                               "arbator.octeon-bootloc", 2 * MiB, &error_fatal);
        {
            MemoryRegion *bw1 = g_new0(MemoryRegion, 1);
            arbator_map_alias(OBJECT(&ams->platform),
                              "arbator.octeon-bootbus-1000",
                              bw1, octeon_soc.bootloc_ram, 0, 2 * MiB,
                              0x10000000ULL);
            MemoryRegion *bw2 = g_new0(MemoryRegion, 1);
            arbator_map_alias(OBJECT(&ams->platform),
                              "arbator.octeon-bootbus-1fc0",
                              bw2, octeon_soc.bootloc_ram, 0, 2 * MiB,
                              0x1fc00000ULL);
            info_report("Octeon: Boot Bus local window (RAM) at phys "
                        "0x10000000 & 0x1fc00000 (remap stub / boot vector)");
        }

        MemoryRegion *car = g_new0(MemoryRegion, 1);
        octeon_soc.l2c_car_size = OCTEON_L2CCAR_SIZE;   /* default: full 1MB */
        memory_region_init_ram(car, OBJECT(&ams->platform),
                               "arbator.octeon-l2ccar", octeon_soc.l2c_car_size,
                               &error_fatal);
        memory_region_add_subregion(get_system_memory(), OCTEON_L2CCAR_BASE, car);
        octeon_soc.l2c_car = car;   /* L2C CAR->cache disable path */

        arbator_urm_add_region("car", OCTEON_L2CCAR_BASE,
                               octeon_soc.l2c_car_size, 4);
        arbator_urm_publish();

        if (octeon_soc.l2c_car_size < OCTEON_L2CCAR_SIZE) {
            MemoryRegion *spill = g_new0(MemoryRegion, 1);
            memory_region_init_io(spill, OBJECT(&ams->platform),
                                  &oct_l2c_car_spill_ops, NULL,
                                  "arbator.octeon-l2ccar-spill",
                                  OCTEON_L2CCAR_SIZE - octeon_soc.l2c_car_size);
            memory_region_add_subregion_overlap(get_system_memory(),
                                                OCTEON_L2CCAR_BASE +
                                                octeon_soc.l2c_car_size,
                                                spill, ARBATOR_PRIO_DEVICE);
        }
        info_report("Octeon: L2C CAR window (win1) at phys 0x%llx, %" PRIu32
                    " bytes (full CN61xx L2 = 1MB) over DDR phys 0 (%" PRIu64
                    "MB)",
                    (unsigned long long)OCTEON_L2CCAR_BASE,
                    octeon_soc.l2c_car_size,
                    (uint64_t)(ram_bytes / MiB));
    }

    octeon_install_exception_stub();

    /* L2 scratch for the boot stub's early stack at kseg3 0xffffffffffff9a80 (phys ~0x1fff8000). */
    {
        MemoryRegion *scratch = g_new0(MemoryRegion, 1);
        memory_region_init_ram(scratch, OBJECT(&ams->platform),
                               "arbator.octeon-l2scratch", 0x100000, &error_fatal);
        memory_region_add_subregion(get_system_memory(), 0x1ff00000ULL, scratch);
        info_report("Octeon: L2 scratch RAM at phys 0x1ff00000 (1MB) "
                    "for early boot stack");
    }

    /* MIO (CSR) window 0x0001180000000000: serial-mm regshift=3 gives LSR +0x28,
     * LCR +0x18, RBR/THR +0x0, DLL/DLH +0x80/+0x88 (cvmx_mio_uart_lsr). */
    MemoryRegion *mio_c = g_new0(MemoryRegion, 1);
    memory_region_init(mio_c, OBJECT(&ams->platform), "octeon.mio",
                       MIO_WINDOW_SIZE);
    MemoryRegion *mlog_mio = g_new0(MemoryRegion, 1);
    memory_region_init_io(mlog_mio, OBJECT(&ams->platform), &oct_mio_ops,
                          NULL, "octeon.mio-log", MIO_WINDOW_SIZE);
    memory_region_add_subregion_overlap(mio_c, 0, mlog_mio,
                                        ARBATOR_PRIO_MIO);
    memory_region_add_subregion(get_system_memory(), OCTEON_MIO_BASE, mio_c);

    MemoryRegion *ciu = g_new0(MemoryRegion, 1);
    memory_region_init_io(ciu, OBJECT(&ams->platform), &oct_ciu_ops,
                          NULL, "octeon.ciu", OCTEON_CIU_SIZE);
    memory_region_add_subregion_overlap(get_system_memory(), OCTEON_CIU_BASE,
                                        ciu, ARBATOR_PRIO_MIO);
    /* CIU -> CPU IP2: UART0 line 34 in SUM0, dispatched by octeon_irq_ip2_ciu; core 1 needs its own. */
    octeon_soc.ciu.cpu_ip2[0] = octeon_soc.cpu->env.irq[2];
    if (machine->smp.cpus > 1) {
        MIPSCPU *cpu1 = MIPS_CPU(qemu_get_cpu(1));
        if (cpu1) {
            octeon_soc.ciu.cpu_ip2[1] = cpu1->env.irq[2];
        }
    }
    oct_ciu_update(0);
    info_report("Octeon: CIU block at phys 0x%llx size 0x%" PRIx64
                " (absorb writes / read->0, dedup log, UART0 line %d -> IP2,"
                " %d core(s) wired)",
                (unsigned long long)OCTEON_CIU_BASE,
                (uint64_t)OCTEON_CIU_SIZE, CIU_UART0_LINE,
                machine->smp.cpus > 1 ? OCTEON_MAX_CORES : 1);

    /* 0x801000 is a guest-kernel global (secondary IRQ setup ptr), not a boot slot: keep plain RAM. */
    if (machine->smp.cpus > 1) {
        info_report("Octeon: SMP boot-slot overlay DISABLED (0x801000 is a "
                    "guest-kernel global, not a boot slot)");
    }

    /* H3C boot descriptor (magic 0xaabbcc01 @0x700, entry @0x718) releases the CPU_UP_PREPARE gate. */
    if (machine->smp.cpus > 1) {
        MemoryRegion *h3cbd = g_new0(MemoryRegion, 1);
        memory_region_init_io(h3cbd, OBJECT(&ams->platform), &oct_h3c_bootdesc_ops,
                              NULL, "octeon.h3c-bootdesc", OCT_H3C_BOOTDESC_SIZE);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            OCT_H3C_BOOTDESC_PHYS, h3cbd,
                                            ARBATOR_PRIO_DEVICE);
        info_report("Octeon: H3C boot descriptor injected at phys 0x%" PRIx64
                    " (magic 0x%llx, ptr 0x%llx)",
                    (uint64_t)OCT_H3C_BOOTDESC_PHYS,
                    (unsigned long long)OCT_H3C_MAGIC,
                    (unsigned long long)OCT_H3C_PTR);

        /* Trap the main core's store to octeon_processor_boot (0x7c9a50); shadow the word. */
        MemoryRegion *bootg = g_new0(MemoryRegion, 1);
        memory_region_init_io(bootg, OBJECT(&ams->platform), &oct_boot_global_ops,
                              NULL, "octeon.boot-global", OCT_BOOT_GLOBAL_SIZE);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            OCT_BOOT_GLOBAL_PHYS, bootg,
                                            ARBATOR_PRIO_DEVICE);
        info_report("Octeon: BootROM-release trap at phys 0x%" PRIx64
                    " (boot word) -> smp_bootstrap",
                    (uint64_t)OCT_BOOT_GLOBAL_PHYS);
    }

    /* Per-CPU CVMSEG (block 1 @0xffffffffffff80f8 = TLS ptr) + IOBDMA: NAPI get-work
     * SENDSINGLE to 0xffffffffffffa200 must read a no_work response from slot 0. */
    {
        MemoryRegion *scr = g_new0(MemoryRegion, 1);
        memory_region_init_io(scr, OBJECT(&ams->platform), &oct_cvmseg_ops,
                              NULL, "octeon.cvmseg", OCT_CVMSEG_SIZE);
        /* Priority 3 beats the 1MB L2 scratch RAM (priority 2), else the async load reads stale bytes. */
        memory_region_add_subregion_overlap(get_system_memory(),
                                            OCT_SCRATCH_BASE,
                                            scr, ARBATOR_PRIO_SCRATCH);

        MemoryRegion *ioio = g_new0(MemoryRegion, 1);
        memory_region_init_io(ioio, OBJECT(&ams->platform), &oct_iobdma_ops,
                              NULL, "octeon.iobdma", 0x100);
        memory_region_add_subregion_overlap(get_system_memory(), OCT_IOBDMA_IO_ADDR,
                                            ioio, ARBATOR_PRIO_SCRATCH);
        info_report("Octeon: per-CPU CVMSEG @0x%" PRIx64 " (%#lx bytes/core, "
                    "block1=TLS), IOBDMA ordered-IO @0x%" PRIx64,
                    (uint64_t)OCT_SCRATCH_BASE,
                    (long)OCT_CVMSEG_SIZE, (uint64_t)OCT_IOBDMA_IO_ADDR);
    }

    /* U-Boot boot-status slab at 0x0001070000000800 (not the MIO window); unmapped stores faulted. */
    create_unimplemented_device("octeon.bootstatus", 0x0001070000000800ULL,
                                0x1000);

    /* SPI window 0x0001070000001000: the CFE loader issues a 9-byte Fast Read frame; it
     * overlaps octeon.bootstatus (reads 0), so priority 1 must win. */
    bool kernel_from_flash = ams->flash_image && !ams->use_bootloader &&
                             !ams->uboot_image && !machine->kernel_filename;
    if (kernel_from_flash) {
        kernel_from_flash =
            arbator_octeon_boot_kernel_from_flash(ams, machine, desc);
    }

    {
        DeviceState *spi_dev = qdev_new(TYPE_OCTEON_SPI);
        /* Boot-ROM staging: copy the loader from flash into win1, satisfying `jal 0x1001484`. */
        if (!ams->uboot_image && !machine->kernel_filename &&
            !kernel_from_flash) {
            /* Stage only the stub (flash[0..0x2000], linked 0xffffffffc1000000) at win1 base:
             * win1+0xa0 must hold its memcpy template.  stage-loader-size=0 makes the stub
             * load stage-1.5 itself and chain-load it via the trampoline at win1+0x4e500. */
            qdev_prop_set_bit(spi_dev, "patch-vtable", false);
            qdev_prop_set_uint32(spi_dev, "stage-stub-size", 0x2000);
            qdev_prop_set_uint64(spi_dev, "stage-base-3", OCTEON_L2CCAR_BASE);
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(spi_dev), &error_fatal);
        /* disidxalias=1 makes L2-as-RAM map linearly; the firmware reads it back
         * (win1+0x3100 `andi v0,<CTL>,1`).  Skipped for a direct flash-kernel boot. */
        if (!kernel_from_flash) {
            octeon_soc.csr.l2c_ctl = OCT_L2C_CTL_DISIDXALIAS;
            info_report("Octeon: L2C CAR mode active (CVMX_L2C_CTL.disidxalias=1,"
                        " win1 0x01000000 ready for stub-staged stage-1.5)");
        } else {
            /* Direct kernel boot: L2-as-RAM is not enabled, so 0x01000000 stays plain DDR. */
            if (octeon_soc.l2c_car) {
                memory_region_set_enabled(octeon_soc.l2c_car, false);
            }
            info_report("Octeon: direct kernel boot: L2C CAR window disabled"
                        " (plain DDR at phys 0x01000000)");
        }
        {
            SSIBus *bus = (SSIBus *)qdev_get_child_bus(DEVICE(spi_dev), "ssi");
            DeviceState *flash = qdev_new("w25q256");
            if (ams->flash_image) {
                /* Writable backend so the guest (jffs2 mtd8) can erase/write the flash image. */
                BlockBackend *blk = blk_new_open(ams->flash_image, NULL, NULL,
                                                 BDRV_O_RDWR, &error_fatal);
                qdev_prop_set_drive_err(flash, "drive", blk, &error_fatal);
            }
            /* 0x0FF3 -> MODE_QIO, dummy field 10 clocks = 5 dummy bytes: m25p80 consumes
             * opcode + 8, the loader's 9-byte frame.  0x5FFF (MODE_STD, 1 dummy byte)
             * shifts every word by +4.  Stay in 3-byte address mode. */
            qdev_prop_set_uint32(flash, "nonvolatile-cfg", 0x0FF3);
            ssi_realize_and_unref(flash, bus, &error_fatal);
            sysbus_connect_irq(SYS_BUS_DEVICE(spi_dev), 0,
                               qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
        }
        memory_region_add_subregion_overlap(get_system_memory(),
                                            OCTEON_FLASHWIN_BASE,
                                            sysbus_mmio_get_region(
                                                SYS_BUS_DEVICE(spi_dev), 0),
                                            ARBATOR_PRIO_DEVICE);

        info_report("Octeon: boot SPI controller (octeon_spi + m25p80 "
                    "n25q128) at phys 0x%x", (unsigned)OCTEON_FLASHWIN_BASE);
    }

    if (serial_hd(0)) {
        qemu_irq ciu_uart0 = qemu_allocate_irq(oct_ciu_set_uart0_line, NULL, 0);
        DeviceState *uart = arbator_create_uart(serial_hd(0), 3, ciu_uart0);
        MemoryRegion *uio = sysbus_mmio_get_region(SYS_BUS_DEVICE(uart), 0);

        memory_region_add_subregion_overlap(mio_c, 0x800ULL, uio,
                                            ARBATOR_PRIO_DEVICE);

        /* High-speed THR (+0x40), past serial-mm's window: forward to the same chardev. */
        OcteonUartHtx *htx = g_new0(OcteonUartHtx, 1);
        htx->chr = serial_hd(0);
        MemoryRegion *htx_mr = g_new0(MemoryRegion, 1);
        memory_region_init_io(htx_mr, OBJECT(&ams->platform),
                              &octeon_uart_htx_ops, htx,
                              "octeon.uart0-htx", 8);
        memory_region_add_subregion_overlap(mio_c, 0x840ULL, htx_mr,
                                            ARBATOR_PRIO_DEVICE);
        info_report("Octeon: MIO_UART0 console at phys 0x1180000000800 "
                    "(serial-mm regshift=3, htx@+0x40 forwarded)");
    } else {
        info_report("Octeon: no serial chardev; MIO_UART0 left unimplemented");
    }

    /* MDIO0/1 at MIO+0x1800/+0x1900 (priority 1) so the switch PHY scan reads real data. */
    {
        static const hwaddr oct_mdio_off[2] = {
            OCT_MIO_MDIO0_OFF, OCT_MIO_MDIO1_OFF,
        };
        for (int b = 0; b < 2; b++) {
            MemoryRegion *mdio_mr = g_new0(MemoryRegion, 1);
            memory_region_init_io(mdio_mr, OBJECT(&ams->platform), &oct_mdio_ops,
                                  &octeon_soc.mdio[b], "octeon.mdio",
                                  OCT_MIO_MDIO_SIZE);
            memory_region_add_subregion_overlap(mio_c, oct_mdio_off[b],
                                                mdio_mr, ARBATOR_PRIO_DEVICE);
        }
        info_report("Octeon: MDIO controllers (cvmx_mdio) at phys "
                    "0x1180000001800/0x1900 (switch PHY @addr 25)");
    }


    create_unimplemented_device("octeon.periph", 0x0001000000ULL, 0x100000);

    /* IPD CLK_COUNT (+0x338) drives octeon_init_cvmcount(); without a ticking counter __udelay hangs. */
    MemoryRegion *ipd = g_new0(MemoryRegion, 1);
    memory_region_init_io(ipd, OBJECT(&ams->platform), &octeon_ipd_ops,
                          NULL, "octeon.ipd", OCTEON_IPD_SIZE);
    memory_region_add_subregion(get_system_memory(), OCTEON_IPD_BASE, ipd);
    info_report("Octeon: IPD block at phys 0x%llx (CLK_COUNT@+0x338, "
                "I/O clock %llu MHz)",
                (unsigned long long)OCTEON_IPD_BASE,
                (unsigned long long)(OCTEON_IO_HZ / 1000000));

    /* Boot-time multiplier CSR read by the loader at offset 0x1e8. */
    MemoryRegion *bootfreq = g_new0(MemoryRegion, 1);
    memory_region_init_io(bootfreq, OBJECT(&ams->platform),
                          &oct_boot_freq_ops, NULL, "octeon.bootfreq",
                          0x1000);
    memory_region_add_subregion_overlap(get_system_memory(), OCT_BOOT_FREQ_BASE,
                                        bootfreq, ARBATOR_PRIO_DEVICE);

    /* DFM clock counter at 0xfff26b00, read by stage-1.5 to derive its MHz. */
    MemoryRegion *dfm = g_new0(MemoryRegion, 1);
    memory_region_init_io(dfm, OBJECT(&ams->platform), &oct_dfm_ops,
                          NULL, "octeon.dfmclk", 8);
    memory_region_add_subregion_overlap(get_system_memory(), OCTEON_DFM_CLK_BASE,
                                        dfm, ARBATOR_PRIO_MIO);

    /* Lowest-priority catch-all over the whole 64-bit space: reads all-ones, writes absorbed. */
    MemoryRegion *catchall = g_new0(MemoryRegion, 1);
    memory_region_init_io(catchall, OBJECT(&ams->platform),
                          &oct_catchall_ops, NULL, "octeon.catchall",
                          (hwaddr)-1);
    memory_region_add_subregion_overlap(get_system_memory(), 0,
                                        catchall, ARBATOR_PRIO_CATCHALL);
    info_report("Octeon: catch-all MMIO at priority -1 (unmodeled reads "
                "return all-ones, writes absorbed)");

    bool boot_configured = kernel_from_flash;

    if (ams->uboot_image) {
        /* Stage only the loader's own size at win1 and phys 0 (kseg0 vectors live in DDR), so
         * the loader's relocation checks are not fooled by leftover flash data. */
        gsize fsz = 0;
        g_autofree char *buf = NULL;
        GError *gerr = NULL;
        if (!g_file_get_contents(ams->uboot_image, &buf, &fsz, &gerr)) {
            error_report("Failed to read U-Boot image '%s': %s",
                         ams->uboot_image, gerr ? gerr->message : "unknown");
            exit(EXIT_FAILURE);
        }
        if (fsz > OCTEON_L2CCAR_SIZE) {
            error_report("U-Boot image too large for the L2C CAR window");
            exit(EXIT_FAILURE);
        }
        arbator_boot_write(0, buf, fsz);
        arbator_boot_write(OCTEON_L2CCAR_BASE, buf, fsz);
        info_report("Octeon: staged loader (%zu bytes) at phys "
                    "0 / 0x01000000 (L2C CAR)",
                    fsz);
        boot_configured = true;
    }

    if (!boot_configured && machine->kernel_filename) {
        uint64_t entry = 0, load_end = 0;
        ArbatorKernelFormat fmt =
            arbator_load_kernel(machine, desc, &entry, &load_end);

        if (fmt == ARBATOR_KERNEL_NONE) {
            error_report("Octeon: failed to load kernel: %s",
                         machine->kernel_filename);
            exit(EXIT_FAILURE);
        }

        arbator_loaderparams.kernel_entry  = entry;
        arbator_loaderparams.kernel_loaded = true;
        /* a2 != 0 selects the BSP init path, a2 == 0 the secondary spinlock. */
        arbator_loaderparams.fw_arg0 = 2;

        if (fmt == ARBATOR_KERNEL_ELF) {
            uint64_t fdt_phys = 0;

            arbator_loaderparams.fw_arg2 = 1;
            /* fw_arg3 = `struct octeon_boot_descriptor *` (from a3): prom_init() walks
             * cvmx_desc_vaddr (+0x188) -> cvmx_bootinfo, then phy_mem_desc_addr (+0x3c). */
            arbator_loaderparams.fw_arg3 =
                arbator_octeon_populate_bootinfo(load_end,
                                                 machine->ram_size,
                                                 ams->cmdline,
                                                 &fdt_phys);
            /* Relocate __dtb_octeon_3xxx, inject the SPI node, fix UART clk (0 = probe fails). */
            arbator_octeon_build_fdt(OCTEON_VALID_FDT_PHYS, fdt_phys);
        }
        boot_configured = true;
    }

    if (!boot_configured) {
        /* Boot the staged L2 windows: the stub sits at win1 base (c100 alias) and loads
         * stage-1.5, which hands off via the trampoline at win1+0x4e500. */
        info_report("Octeon: booting from stage-1 stub (c100, phys 0x01000000"
                    " win1) -> stage-1.5 loader (win1, phys 0x01000000)");
    }
}
