/*
 * EcoNet EN7523 SoC device.
 *
 * The SoC owns the interrupt controller and every memory mapped peripheral
 * of the EN7523 family: the SCU, the frame engine and switch, the serial
 * flash controller with its NFI DMA engine, GPIO, I2C, crypto, USB and the
 * UART.  The machine only provides DRAM, the CPUs and the boot loader, and
 * wires the CPU interrupt lines to this device.
 *
 * Peripherals use the fixed address map of the SoC, so the device maps its
 * own regions during realize.  Board specific wiring is limited to the
 * backends of the switch ports and the flash image.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_ARBATOR_EN7523_SOC_H
#define HW_ARM_ARBATOR_EN7523_SOC_H

#include "qemu/osdep.h"
#include "hw/arbator/arbator.h"
#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define EN7523_SOC_MAX_CPUS 4

#define EN7523_RAM_BASE 0x80000000

#define TYPE_EN7523_SOC "en7523-soc"
OBJECT_DECLARE_SIMPLE_TYPE(En7523SocState, EN7523_SOC)

struct En7523SocState {
    SysBusDevice parent_obj;

    /* Flash image path and part number from the board; opened in realize. */
    char *flash_path;
    char *flash_model;
    uint32_t num_cpus;
    /* Switch port backends owned by the machine, not by this device. */
    const ArbatorNetPorts *net_ports;

    DeviceState *gic;
    DeviceState *i2c;

    MemoryRegion scu;
    MemoryRegion flash_window;
};

/* Attach the board port backends before realize. */
void en7523_soc_set_net_ports(En7523SocState *s, const ArbatorNetPorts *ports);

/* I2C bus of the SoC, for the board to attach its slaves. */
I2CBus *en7523_soc_i2c_bus(En7523SocState *s);

/* The GIC, so the board can wire the CPU interrupt and FIQ lines to it. */
DeviceState *en7523_soc_gic(En7523SocState *s);

#endif /* HW_ARM_ARBATOR_EN7523_SOC_H */
