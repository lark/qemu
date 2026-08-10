/*
 * Atheros AR71XX/AR724X/AR913X SPI controller (Linux spi-ath79.c).
 * Direct mode (FS.GPIO=0): accesses to the memory-mapped window are forwarded
 * to the m25p80 device on the SSI bus, so MMIO and bit-bang share one flash.
 * GPIO mode (FS.GPIO=1): the guest toggles CLK/DO via IOC and reads RDS.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ATH79_SPI_H
#define HW_ATH79_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define ATH79_SPI_FS    0x00  /* Function Select */
#define ATH79_SPI_CTRL  0x04  /* SPI Control */
#define ATH79_SPI_IOC   0x08  /* SPI I/O Control */
#define ATH79_SPI_RDS   0x0C  /* Read Data Shift */

#define ATH79_SPI_FS_GPIO   BIT(0)  /* Enable GPIO mode */

#define ATH79_SPI_CTRL_REMAP_OFF  BIT(6)  /* 0=boot remap active, 1=remap off */

#define ATH79_SPI_IOC_DO    BIT(0)   /* Data Out pin */
#define ATH79_SPI_IOC_CLK   BIT(8)   /* CLK pin */
#define ATH79_SPI_IOC_CS(n) BIT(16 + (n))  /* CS for chip select n */

#define ATH79_SPI_NUM_CS    3          /* chip selects */
#define ATH79_SPI_MMIO_SIZE 0x1000     /* register space */

#define TYPE_ATH79_SPI "ath79-spi"
OBJECT_DECLARE_SIMPLE_TYPE(ATH79SPIState, ATH79_SPI)

struct ATH79SPIState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;   /* 4KB register window, overlaid on the physmap */

    MemoryRegion mmio_physmap;   /* flash window, mapped at 0x1F000000 */

    /* XIP alias: flash[0:xip_size] at xip_base while boot remap is active
     * (CTRL bit 6 = 0, the reset state); machine sets base/size. */
    MemoryRegion xip_alias;
    bool          xip_alias_mapped;
    uint64_t      xip_base;
    uint64_t      xip_size;

    uint32_t fs;
    uint32_t ctrl;
    uint32_t ioc;

    SSIBus *ssi;

    /* NOR size cap: accesses past this read back 0xFF ("flash-size" prop). */
    uint64_t flash_size;

    /* Last 4K sector erased by the physmap write path; NOR bits only clear,
     * so a fresh sector must be erased before its first program. */
    uint32_t physmap_erased_sector;

    bool     physmap_cs_asserted;   /* CS of the physmap forwarder */

    qemu_irq  cs_irq[ATH79_SPI_NUM_CS];

    int      clk_state;
    int      cs_state[ATH79_SPI_NUM_CS];
    uint8_t  tx_byte;
    int      tx_bit_pos;
    uint32_t rds_shift;   /* 32-bit receive shift register */
    int      rds_count;   /* number of bytes accumulated in rds_shift */
};

#endif /* HW_ATH79_SPI_H */