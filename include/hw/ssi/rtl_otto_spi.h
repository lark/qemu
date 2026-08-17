/*
 * Realtek "Otto Gen 3" SPI-NOR Controller Emulation
 *
 * The RTL8198D MSDK U-Boot identifies its controller as "Otto SPI NOR
 * flash cntlr. Gen. 3" (see boot.stage1 strings).  Registers:
 *   SFCR   +0x04  configuration
 *   SFCSR  +0x08  control/status: bit31 = controller ready/responds,
 *                  bits[11:10] = tx/rx FIFO empty (both set when idle)
 *   SFDR   +0x0c  data (command/address in, read data out)
 *
 * The flash backing is a real m25p80 device on the controller's SSI bus,
 * backed by the flash image file.  The memory-mapped physmap window
 * @0x14000000 forwards every access to that same device, so the kernel's
 * direct-map reads and its SPI-controller writes share ONE source of
 * truth (the m25p80 storage/file).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RTL_OTTO_SPI_H
#define HW_RTL_OTTO_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

/* Register offsets (relative to the controller base, phys 0x18001200) */
#define RTL_SPI_SFCR   0x04  /* configuration */
#define RTL_SPI_SFCSR  0x08  /* control/status */
#define RTL_SPI_SFDR   0x0c  /* data (command/address in, read data out) */

/* Register-space MMIO size */
#define RTL_OTTO_SPI_MMIO_SIZE 0x14

/* Memory-mapped flash window size: 64MB, matching the kernel's physmap
 * probe of the RTL8198D flash.  The machine maps this window at
 * phys 0x14000000 (kseg1 0x94000000). */
#define RTL_OTTO_SPI_PHYSMAP_SIZE 0x04000000

#define TYPE_RTL_OTTO_SPI "rtl-otto-spi"
OBJECT_DECLARE_SIMPLE_TYPE(RtlOttoSPIState, RTL_OTTO_SPI)

struct RtlOttoSPIState {
    SysBusDevice parent_obj;

    /* Register-space MMIO (RTL_OTTO_SPI_MMIO_SIZE) at the controller
     * base.  Exposed as sysbus MMIO region 0; the machine maps it at
     * phys 0x18001200. */
    MemoryRegion mmio;

    /* Memory-mapped flash window (physmap) forwarding every access to
     * the m25p80 device on the SSI bus.  Exposed as sysbus MMIO region 1;
     * the machine maps it at phys 0x14000000. */
    MemoryRegion mmio_physmap;

    /* SSI bus to the physical SPI-NOR device (child bus "ssi") */
    SSIBus *ssi;

    /* CS GPIO IRQ output driving the flash chip-select (active-low CSB0).
     * The machine connects it to the flash's "ssi-gpio-cs" input with
     * sysbus_connect_irq(). */
    qemu_irq cs_irq;

    /* Register state */
    uint32_t sfcr;
    uint32_t sfcsr;
    uint32_t sfd_out;     /* last byte shifted back from the flash   */
    bool     busy;        /* a transfer was just triggered           */
    bool     cs_asserted; /* current CS state                        */

    /* Real NOR size in bytes (window cap).  Accesses past this return
     * erased 0xFF.  Set via the "flash-size" property. */
    uint64_t flash_size;

    /* Last 4K sector already erased by the physmap write path.
     * Memory-mapped NOR writes only AND-clear bits, so a fresh sector
     * must be erased before its first program in a QEMU run.  Window
     * writes are sequential, so a single "last erased sector" tracker
     * is sufficient. */
    uint32_t physmap_erased_sector;
};

#endif /* HW_RTL_OTTO_SPI_H */
