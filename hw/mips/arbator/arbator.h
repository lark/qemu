/*
 * Arbator MIPS machine: live machine/platform state for the MIPS boards
 * (ath79, Realtek RTL8198D and Octeon).  The descriptor model lives in
 * hw/arbator/arbator.h.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ARBATOR_MIPS_H
#define ARBATOR_MIPS_H

#include "qom/object.h"
#include "qemu/units.h"
#include "hw/core/sysbus.h"
#include "hw/core/boards.h"
#include "net/net.h"
#include "hw/net/ath79_eth.h"
#include "system/block-backend-common.h"
#include "hw/arbator/arbator.h"

/* MIPS boards extend the common descriptor with switch/GPIO wiring. */
typedef struct ArbatorMipsPlatformDesc {
    ArbatorPlatformDesc base;

    /* Switch family as an ATH79EthFamily value. */
    int         switch_family;
    uint32_t    switch_mmio_base;
    uint8_t     num_ports;
    uint8_t     cpu_port_id;

    /* Switch port id of each panel port, in hardware panel order. */
    const uint8_t   *panel_ports;
    uint8_t         num_panel_ports;

    hwaddr          uart_base;

    uint32_t        wifi_mmio_base;   /* 0 = no WiFi stub */
    uint32_t        wifi_mmio_size;

    uint8_t         i2c_sda_gpio;   /* 0 = no I2C bus via GPIO bit-bang */
    uint8_t         i2c_scl_gpio;
} ArbatorMipsPlatformDesc;

static inline const ArbatorMipsPlatformDesc *
arbator_mips_desc(const ArbatorPlatformDesc *desc)
{
    return container_of(desc, ArbatorMipsPlatformDesc, base);
}

#define TYPE_ARBATOR_PLATFORM "arbator-platform"
OBJECT_DECLARE_SIMPLE_TYPE(ArbatorPlatformState, ARBATOR_PLATFORM)

#define TYPE_ARBATOR_MACHINE "arbator-machine"
OBJECT_DECLARE_SIMPLE_TYPE(ArbatorMachineState, ARBATOR_MACHINE)

#define ARBATOR_FLASH_BASE  0x1F000000  /* kseg window holding the reset vector */

/* XIP alias: flash[0:4MiB] at the reset vector while the guest keeps SPI
 * CTRL bit 6 clear.  Passed to the SPI device as "xip-base"/"xip-size". */
#define ARBATOR_XIP_BASE    0x1FC00000
#define ARBATOR_XIP_SIZE    4 * MiB

struct ArbatorPlatformState {
    DeviceState parent_obj;

    const ArbatorPlatformDesc *desc;

    BlockBackend    *blk;   /* flash image, shared with m25p80; NULL if none */

    ATH79EthState   *switch_dev;
    DeviceState     *uart_dev;
    DeviceState     *intc_dev;

    uint32_t         gpio_oe;
    uint32_t         gpio_out;
    uint32_t         gpio_in;
};

/* Inputs of arbator_cpu_reset; each vendor fills what its boot needs. */
typedef struct ArbatorLoaderParams {
    uint64_t kernel_entry;
    bool     kernel_loaded;
    uint64_t fw_arg0;   /* a0: UHI boot magic */
    uint64_t fw_arg1;   /* a1: argc           */
    uint64_t fw_arg2;   /* a2: argv (char **) */
    uint64_t fw_arg3;   /* a3: envp, or on Octeon a struct
                         * octeon_boot_descriptor * (kseg0 ptr) */
    uint64_t uboot_entry;
    bool     uboot_loaded;
} ArbatorLoaderParams;

struct ArbatorMachineState {
    MachineState parent_obj;
    ArbatorPlatformState platform;
    char *model;
    char *flash_image;

    /* Panel port backends from -M arbator,portN=... (see arbator-net.c). */
    ArbatorNetPorts net_ports;

    char *cmdline;  /* Octeon: via bootdesc argc/argv; NULL = built-in default */
    char *uboot_image;  /* Realtek: decompressed U-Boot booted directly */

    /* Octeon flash boot: false (default) strips the vendor "H3C_+k+f" kernel
     * from the "kernel" partition and UHI-boots it; true runs the on-flash
     * bootloader (the CFE on the h3c-mini-m60). */
    bool use_bootloader;

    bool urm;   /* unwritten-read monitor; needs a URM-enabled build */

    ArbatorLoaderParams loader;

    /* ath79 SoC-specific memory regions. */
    struct {
        /* Mirror just above RAM: the ath79 kernel sizes RAM by probing
         * ever larger offsets and must see aliasing, not a bus error. */
        MemoryRegion ram_alias;
        /* QCA956x 64KiB SRAM at 0x1D000000: lock magic + early C stack. */
        MemoryRegion hornet_lock;
        /* Stubs filled with 0xFF so every status bit reads back set. */
        MemoryRegion ddr_tap;   /* 0x18107000, 4 KiB */
        MemoryRegion ddr_phy;   /* 0x18110000, 64 KiB */
    } ath79;
};

#endif /* ARBATOR_MIPS_H */