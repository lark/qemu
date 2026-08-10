/*
 * Arbator Platform Emulation - Atheros (ath79) machine init path
 * ath79 SoC bring-up (sysctl/PLL, MISC INTC, GPIO, switch, GMAC, SPI,
 * UART) on the shared arbator framework; the Realtek path is rtl.c.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/char/serial.h"
#include "hw/intc/ath79_misc_intc.h"
#include "hw/misc/ath79_sysctl.h"
#include "hw/misc/unimp.h"
#include "hw/gpio/ath79_gpio.h"
#include "hw/i2c/bitbang_i2c.h"
#include "hw/i2c/i2c.h"
#include "hw/ssi/ath79_spi.h"
#include "hw/net/ath79_gmac.h"
#include "net/net.h"
#include "target/mips/cpu.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "system/block-backend-global-state.h"
#include "system/memory.h"
#include "exec/cpu-common.h"
#include CONFIG_DEVICES
#include "hw/arbator/arbator-urm.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"

/* ============ SoC helpers (ath79 only; Realtek never uses these) ============ */

/* GPIO pin count per SoC family (Linux ath79 driver GPIO_COUNT values). */
static uint32_t arbator_gpio_count_for_soc(ArbatorSoCType soc)
{
    switch (soc) {
    case SOC_QCA9561:
    case SOC_QCA9563:
        return 23;          /* QCA956X_GPIO_COUNT */
    case SOC_AR9344:
        return 24;          /* AR934X_GPIO_COUNT */
    case SOC_QCA9531:
    case SOC_QCA9533:
        return 18;          /* QCA953X_GPIO_COUNT */
    case SOC_AR9331:
        return 16;          /* AR933X_GPIO_COUNT */
    default:
        g_assert_not_reached();
    }
}

/* AR934x and later invert GPIO OE polarity: 0 = output, 1 = input. */
static bool arbator_gpio_oe_inverted_for_soc(ArbatorSoCType soc)
{
    switch (soc) {
    case SOC_QCA9561:
    case SOC_QCA9563:
    case SOC_AR9344:
    case SOC_QCA9531:
    case SOC_QCA9533:
        return true;
    case SOC_AR9331:
        return false;
    default:
        g_assert_not_reached();
    }
}

static Ath79SysctlSoC arbator_sysctl_soc_for_soc(ArbatorSoCType soc)
{
    switch (soc) {
    case SOC_AR9331:
        return ATH79_SYSCTL_SOC_AR933X;
    case SOC_QCA9561:
    case SOC_QCA9563:
        return ATH79_SYSCTL_SOC_QCA956X;
    case SOC_QCA9531:
    case SOC_QCA9533:
        return ATH79_SYSCTL_SOC_QCA953X;
    default:
        return ATH79_SYSCTL_SOC_AR934X;
    }
}

/* ============ ath79 machine init ============ */
void arbator_ath79_machine_init(ArbatorMachineCtx *ctx)
{
    MachineState *machine = ctx->machine;
    const ArbatorPlatformDesc *desc = ctx->desc;
    ArbatorMachineState *ams = ARBATOR_MACHINE(machine);
    MIPSCPU *cpu;
    CPUMIPSState *env;
    DeviceState *intc;
    uint64_t entry = 0;
    bool kernel_loaded = false;

    arbator_machine_prepare(ctx);
    cpu = ctx->cpu;
    env = &cpu->env;

    /* SoC sysctl: RESET block (revision at 0x90, bootstrap at 0x0c/0xAC),
     * PLL and DDR stub; mapped so the MISC INTC wins at 0x18060010. */
    {
        DeviceState *sysctl = qdev_new(TYPE_ATH79_SYSCTL);

        qdev_prop_set_uint32(sysctl, "soc",
                             arbator_sysctl_soc_for_soc(desc->soc_type));
        qdev_prop_set_uint64(sysctl, "cpu-freq-hz", desc->cpu_freq_hz);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sysctl), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(sysctl), 0, 0x18060000);
        sysbus_mmio_map(SYS_BUS_DEVICE(sysctl), 1, 0x18050000);
        sysbus_mmio_map(SYS_BUS_DEVICE(sysctl), 2, 0x18000000);
    }

    /* MISC INTC: peripheral IRQs aggregated into CPU IP6. */
    intc = qdev_new(TYPE_ATH79_MISC_INTC);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(intc), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(intc), 0, ATH79_MISC_INTC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(intc), 0, env->irq[6]);

    /* ath79 SPI + m25p80 flash (owned here): the controller forwards its
     * 16 MiB physmap window at 0x1F000000 to the m25p80 over SSI, overlays
     * 4 KiB of registers at priority 1, and builds the 0x1FC00000 XIP alias. */

    if (ams->flash_image) {
        ams->platform.blk = blk_new_open(ams->flash_image, NULL, NULL,
                                          BDRV_O_RDWR, &error_fatal);
    }

    {
        DeviceState *spi_dev = qdev_new(TYPE_ATH79_SPI);
        qdev_prop_set_uint64(spi_dev, "flash-size",
                             (uint64_t)desc->flash_size_mb * MiB);
        qdev_prop_set_uint64(spi_dev, "xip-base", ARBATOR_XIP_BASE);
        qdev_prop_set_uint64(spi_dev, "xip-size", ARBATOR_XIP_SIZE);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(spi_dev), &error_fatal);
        {
            SSIBus *bus = (SSIBus *)qdev_get_child_bus(DEVICE(spi_dev), "ssi");
            DeviceState *flash = qdev_new("gd25q127c");
            if (ams->platform.blk) {
                qdev_prop_set_drive_err(flash, "drive", ams->platform.blk,
                                        &error_fatal);
            }
            ssi_realize_and_unref(flash, bus, &error_fatal);
            sysbus_connect_irq(SYS_BUS_DEVICE(spi_dev), 0,
                               qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
        }

        ams->platform.intc_dev = intc;

        memory_region_add_subregion(get_system_memory(), ARBATOR_FLASH_BASE,
                                    sysbus_mmio_get_region(
                                        SYS_BUS_DEVICE(spi_dev), 1));
        memory_region_add_subregion_overlap(get_system_memory(),
                                            ARBATOR_FLASH_BASE,
                                            sysbus_mmio_get_region(
                                                SYS_BUS_DEVICE(spi_dev), 0),
                                            1); /* priority 1, over window */
    }

    /* RAM at physical 0: the kseg0 base 0x80000000 maps there (top 3 bits
     * masked). */
    memory_region_add_subregion(get_system_memory(), 0, machine->ram);

    /* Mirror RAM one slot higher: early size detection probes up to 128 MB
     * and real silicon wraps the bus beyond RAM, where QEMU would raise a
     * data-bus error instead. */
    arbator_map_alias(OBJECT(machine), "arbator.ram-alias", &ams->ram_alias,
                      machine->ram, 0, machine->ram_size,
                      machine->ram_size);

    arbator_urm_add_region("ddr", 0, machine->ram_size, 4);
    arbator_urm_publish();

    /* QCA956x Hornet SRAM (phys 0x1D000000): early stack at 0xBD001800, tap
     * calibration at 0xBD007F00, lock at 0xBD000000 expects 0x12345678. */
    {
        memory_region_init_ram(&ams->hornet_lock, OBJECT(&ams->platform),
                               "arbator.hornet-lock", 64 * KiB,
                               &error_fatal);
        uint32_t *magic = memory_region_get_ram_ptr(&ams->hornet_lock);
        *magic = cpu_to_be32(0x12345678);
        memory_region_add_subregion(get_system_memory(), 0x1D000000,
                                    &ams->hornet_lock);
    }

    /* GPIO -> MISC INTC bit 2; mapped early because i2c-gpio pokes it. */
    {
        DeviceState *gpio = qdev_new(TYPE_ATH79_GPIO);
        qdev_prop_set_uint32(gpio, "ngpios",
                             arbator_gpio_count_for_soc(desc->soc_type));
        qdev_prop_set_bit(gpio, "oe-inverted",
                          arbator_gpio_oe_inverted_for_soc(desc->soc_type));
        sysbus_realize_and_unref(SYS_BUS_DEVICE(gpio), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gpio), 0, ATH79_GPIO_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(gpio), 0,
                           qdev_get_gpio_in(ams->platform.intc_dev, 2));

        if (desc->i2c_sda_gpio) {
            DeviceState *i2c_bridge =
                sysbus_create_simple(TYPE_GPIO_I2C, -1, NULL);
            I2CBus *i2c_bus =
                I2C_BUS(qdev_get_child_bus(i2c_bridge, "i2c"));

            qdev_connect_gpio_out(gpio, desc->i2c_sda_gpio,
                                  qdev_get_gpio_in(i2c_bridge, 0));
            qdev_connect_gpio_out(gpio, desc->i2c_scl_gpio,
                                  qdev_get_gpio_in(i2c_bridge, 1));
            qdev_connect_gpio_out(i2c_bridge, 0,
                                  qdev_get_gpio_in(gpio, desc->i2c_sda_gpio));

            /* PT7C4337 (DS1337) at 0x68: reads return the host clock. */
            I2CSlave *rtc = i2c_slave_new("pt7c4337", 0x68);
            /* The ath79 RTC driver misreads the two-digit BCD year, so feed
             * the full year-1900 value (0xC6 for 2026); "year-workaround". */
            qdev_prop_set_bit(DEVICE(rtc), "year-workaround", true);
            i2c_slave_realize_and_unref(rtc, i2c_bus, &error_fatal);
        }
    }

    /* Switch: IRQ to MISC INTC bit 12 (MISC_INT_ETHSW) */
    {
        DeviceState *sw = qdev_new(TYPE_ATH79_ETH);
        ATH79EthState *swstate;
        qdev_prop_set_uint8(sw, "family", desc->switch_family);
        qdev_prop_set_uint8(sw, "cpu-port", desc->cpu_port_id);

        /* Panel ports 1..N (WAN, LAN1-4), in hardware order. */
        {
            ArbatorNetEndpoint eps[ARBATOR_NET_MAX_PORTS];
            unsigned n_eps = 0;

            swstate = ATH79_ETH(sw);
            for (unsigned i = 0; i < desc->num_panel_ports; i++) {
                eps[n_eps++] = (ArbatorNetEndpoint) {
                    .kind = ARBATOR_NET_ENDPOINT_SWITCH,
                    .core = &swstate->core,
                    .port = desc->panel_ports[i],
                };
            }
            arbator_net_bind(&ams->net_ports, eps, n_eps, &error_fatal);
        }

        sysbus_realize_and_unref(SYS_BUS_DEVICE(sw), &error_fatal);
        if (desc->switch_mmio_base) {
            sysbus_mmio_map(SYS_BUS_DEVICE(sw), 0, desc->switch_mmio_base);
        }
        sysbus_connect_irq(SYS_BUS_DEVICE(sw), 0,
                           qdev_get_gpio_in(ams->platform.intc_dev, 12));
        ams->platform.switch_dev = ATH79_ETH(sw);
    }

    /* UART: IRQ to MISC INTC bit 3 (MISC_INT_UART) */
    {
        DeviceState *uart =
            arbator_create_uart(serial_hd(0), 2,
                                qdev_get_gpio_in(ams->platform.intc_dev, 3));

        sysbus_mmio_map(SYS_BUS_DEVICE(uart), 0, desc->uart_base);
        ams->platform.uart_dev = uart;
    }

    /* WiFi (wmac) stub: keeps userspace probing from hanging */
    if (desc->wifi_mmio_base) {
        create_unimplemented_device("ath9k-wmac",
                                    desc->wifi_mmio_base,
                                    desc->wifi_mmio_size ?: 0x20000);
    }

    /* DDR PHY/tap controller (0x18107000-0x1811FFFF) inside the WiFi stub:
     * the bootloader polls tap status bit 1; 0xFF makes all bits read set. */
    {
        memory_region_init_ram(&ams->ddr_tap, OBJECT(&ams->platform),
                               "arbator.ddr-tap", 4 * KiB, &error_fatal);
        memset(memory_region_get_ram_ptr(&ams->ddr_tap), 0xFF, 4 * KiB);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            0x18107000, &ams->ddr_tap, 2);

        memory_region_init_ram(&ams->ddr_phy, OBJECT(&ams->platform),
                               "arbator.ddr-phy", 64 * KiB, &error_fatal);
        memset(memory_region_get_ram_ptr(&ams->ddr_phy), 0xFF, 64 * KiB);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            0x18110000, &ams->ddr_phy, 2);
    }

    /* GMAC0: MII busy flag (0x34) reads 0 so U-Boot's MDIO poll exits. */
    {
        DeviceState *gmac0 = qdev_new(TYPE_ATH79_GMAC);
        sysbus_realize(SYS_BUS_DEVICE(gmac0), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gmac0), 0, 0x19000000);
        sysbus_connect_irq(SYS_BUS_DEVICE(gmac0), 0, env->irq[4]);
    }

    /* GMAC1: the S27 switch PHY hangs off this MDIO bus, which is also the
     * switch's CPU-port data path. */
    {
        DeviceState *gmac1 = qdev_new(TYPE_ATH79_GMAC);
        ATH79GMACState *g1 = ATH79_GMAC(gmac1);
        sysbus_realize(SYS_BUS_DEVICE(gmac1), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(gmac1), 0, 0x1a000000);
        sysbus_connect_irq(SYS_BUS_DEVICE(gmac1), 0, env->irq[5]);
        if (ams->platform.switch_dev) {
            g1->switch_dev  = ams->platform.switch_dev;
            g1->cpu_port_id = ams->platform.switch_dev->core.cpu_port_id;
            ams->platform.switch_dev->cpu_gmac = g1;
        }
    }

    /* Boot order: flash (m25p80), -kernel (ELF/uImage/raw), reset vector. */

    if (machine->kernel_filename && !kernel_loaded) {
        uint64_t load_end = 0;

        if (arbator_load_kernel(machine, desc, &entry, &load_end) ==
            ARBATOR_KERNEL_NONE) {
            error_report("Failed to load kernel: %s",
                         machine->kernel_filename);
            exit(EXIT_FAILURE);
        }
        kernel_loaded = true;
    }

    /* cpu_reset() clobbers PC after init; arbator_cpu_reset() sets it. */
    arbator_loaderparams.kernel_entry = entry;
    arbator_loaderparams.kernel_loaded = kernel_loaded;

    /* UHI boot args in low RAM: a0=2 (UHI magic), a1=argc, a2=argv,
     * a3=envp; the OpenWrt ar71xx kernel derefs NULL without them. */
    if (kernel_loaded) {
        const hwaddr boot_paddr = 0x4000;
        const uint32_t boot_vaddr = 0x80000000 | boot_paddr;
        g_autofree char *cmdline_alloc = NULL;
        const char *cmdline;
        if (machine->kernel_cmdline && machine->kernel_cmdline[0]) {
            cmdline_alloc = g_strdup(machine->kernel_cmdline);
            cmdline = cmdline_alloc;
        } else if (desc->cmdline_extra) {
            cmdline_alloc = g_strdup_printf("console=ttyS0,115200 %s",
                                            desc->cmdline_extra);
            cmdline = cmdline_alloc;
        } else {
            cmdline = "console=ttyS0,115200";
        }
        g_autofree char *board_env = g_strdup_printf("board=%s",
            desc->board_name ? desc->board_name : desc->name);
        uint32_t argv_buf[3], envp_buf[2];

        physical_memory_write(boot_paddr, cmdline, strlen(cmdline) + 1);
        physical_memory_write(boot_paddr + 0x100, board_env,
                                  strlen(board_env) + 1);

        /* Big-endian pointer arrays; fw_init_cmdline() copies argv[1]. */
        envp_buf[0] = cpu_to_be32(cpu_mips_phys_to_kseg0(NULL,
                                                         boot_paddr + 0x100));
        envp_buf[1] = 0;
        physical_memory_write(boot_paddr + 0x200, envp_buf,
                                  sizeof(envp_buf));

        argv_buf[0] = cpu_to_be32(cpu_mips_phys_to_kseg0(NULL, boot_paddr));
        argv_buf[1] = cpu_to_be32(cpu_mips_phys_to_kseg0(NULL, boot_paddr));
        argv_buf[2] = 0;
        physical_memory_write(boot_paddr + 0x210, argv_buf,
                                  sizeof(argv_buf));

        arbator_loaderparams.fw_arg0 = 2;       /* argc */
        arbator_loaderparams.fw_arg1 = boot_vaddr + 0x210;  /* argv */
        arbator_loaderparams.fw_arg2 = boot_vaddr + 0x200;  /* envp */
        arbator_loaderparams.fw_arg3 = 0;
    }

    if (!kernel_loaded) {
        info_report("No kernel specified, CPU starts from MIPS reset vector");
    }
}
