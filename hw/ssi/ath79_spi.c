/*
 * Atheros AR71XX/AR724X/AR913X SPI controller (based on spi-ath79.c).
 * Two modes: direct/physmap, where every flash access is forwarded to the
 * m25p80 on the SSI bus so the memory-mapped and bit-bang paths share one
 * source of truth; and GPIO bit-bang driven through IOC/RDS.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/ssi/ath79_spi.h"
#include "hw/ssi/ssi.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "system/memory.h"
#include "system/address-spaces.h"
#include "migration/vmstate.h"

#define ATH79_SPI_ERR_DEBUG 0
#define DB_PRINT_L(lvl, fmt, args...) do { \
    if (ATH79_SPI_ERR_DEBUG >= lvl) { \
        qemu_log("%s: " fmt, __func__, ## args); \
    } \
} while (0)
#define DB_PRINT(fmt, args...) DB_PRINT_L(1, fmt, ## args)

/* The XIP boot alias (flash[0:xip-size] at xip-base while CTRL bit 6 = 0) is
 * configured by the machine via the "xip-base"/"xip-size" properties. */

/* Toggle the XIP alias from CTRL bit 6: 0 = remap active (alias mapped),
 * 1 = remap off.  The bootloader writes 0x40 to CTRL after relocating, as on
 * real AR9xxx hardware. */
static void ath79_spi_update_xip_alias(ATH79SPIState *s)
{
    bool want_mapped = !(s->ctrl & ATH79_SPI_CTRL_REMAP_OFF);

    if (want_mapped && !s->xip_alias_mapped) {
        /* Priority 1 so the alias wins over the physmap window at xip_base; it
         * shares the m25p80 data via the physmap forwarder. */
        memory_region_add_subregion_overlap(get_system_memory(),
                                            s->xip_base,
                                            &s->xip_alias, 1);
        s->xip_alias_mapped = true;
    } else if (!want_mapped && s->xip_alias_mapped) {
        memory_region_del_subregion(get_system_memory(), &s->xip_alias);
        s->xip_alias_mapped = false;
    }
}

static void ath79_spi_reset(DeviceState *dev)
{
    ATH79SPIState *s = ATH79_SPI(dev);
    int i;

    s->fs = 0;       /* Direct mode: flash memory-mapped */
    s->ctrl = 0;     /* Boot remap active (bit 6 = 0) */
    s->ioc = 0;
    s->clk_state = 0;
    s->physmap_erased_sector = ~0U;
    s->physmap_cs_asserted = false;
    for (i = 0; i < ATH79_SPI_NUM_CS; i++) {
        s->cs_state[i] = 1;  /* CS inactive (high) */
        if (s->cs_irq[i]) {
            qemu_irq_raise(s->cs_irq[i]);
        }
    }
    s->tx_byte = 0;
    s->tx_bit_pos = 0;
    s->rds_shift = 0;
    s->rds_count = 0;

    ath79_spi_update_xip_alias(s);
}

static uint8_t ath79_spi_do_transfer(ATH79SPIState *s, uint8_t tx)
{
    uint8_t rx = ssi_transfer(s->ssi, tx);
    DB_PRINT("SSI transfer: tx=0x%02x rx=0x%02x\n", tx, rx);
    return rx;
}

static void ath79_spi_flush_bits(ATH79SPIState *s)
{
    if (s->tx_bit_pos > 0) {
        uint8_t rx;
        s->tx_byte <<= (8 - s->tx_bit_pos);
        rx = ath79_spi_do_transfer(s, s->tx_byte);
        s->rds_shift = (s->rds_shift << 8) | rx;
        s->rds_count++;
        s->tx_byte = 0;
        s->tx_bit_pos = 0;
    }
}

static void ath79_spi_ioc_write(ATH79SPIState *s, uint32_t new_ioc)
{
    int new_clk, new_do;
    int i;

    new_clk = (new_ioc & ATH79_SPI_IOC_CLK) ? 1 : 0;
    new_do = (new_ioc & ATH79_SPI_IOC_DO) ? 1 : 0;

    for (i = 0; i < ATH79_SPI_NUM_CS; i++) {
        int new_cs = (new_ioc & ATH79_SPI_IOC_CS(i)) ? 1 : 0;
        if (new_cs != s->cs_state[i]) {
            s->cs_state[i] = new_cs;
            /* Drive the CS GPIO: 0=asserted(low), 1=deasserted(high) */
            if (s->cs_irq[i]) {
                if (new_cs == 0) {
                    qemu_irq_lower(s->cs_irq[i]);
                } else {
                    qemu_irq_raise(s->cs_irq[i]);
                }
            }
            /* CS asserted: reset shift register for new transaction */
            if (new_cs == 0) {
                s->rds_shift = 0;
                s->rds_count = 0;
            }
        }
    }

    {
        int cs_asserted = 0;
        for (i = 0; i < ATH79_SPI_NUM_CS; i++) {
            if (s->cs_state[i] == 0) {
                cs_asserted = 1;
                break;
            }
        }

        if (!cs_asserted && s->tx_bit_pos > 0) {
            ath79_spi_flush_bits(s);
        }
    }

    if (new_clk == 1 && s->clk_state == 0) {
        int cs_asserted = 0;
        for (i = 0; i < ATH79_SPI_NUM_CS; i++) {
            if (s->cs_state[i] == 0) {
                cs_asserted = 1;
                break;
            }
        }

        if (cs_asserted) {
            s->tx_byte = (s->tx_byte << 1) | new_do;
            s->tx_bit_pos++;

            DB_PRINT("CLK rising: DO=%d, tx_byte=0x%02x, bit_pos=%d\n",
                     new_do, s->tx_byte, s->tx_bit_pos);

            if (s->tx_bit_pos == 8) {
                uint8_t rx = ath79_spi_do_transfer(s, s->tx_byte);
                s->rds_shift = (s->rds_shift << 8) | rx;
                s->rds_count++;
                s->tx_byte = 0;
                s->tx_bit_pos = 0;
            }
        }
    }

    s->clk_state = new_clk;
    s->ioc = new_ioc;
}

/* ===================================================================
 * physmap window -> SPI real-time forwarding.  The kernel reaches the SPI-NOR
 * through a direct-mapped window at phys 0x1F000000 (long reads, XIP) and the
 * controller registers (erase, program, bit-bang).  A RAM-backed window would
 * diverge after any write, so every window access is forwarded to the m25p80
 * as a standard READ/PP/ERASE frame with a 3-byte big-endian address.
 * =================================================================== */
#define ATH79_NOR_READ        0x03
#define ATH79_NOR_WREN        0x06
#define ATH79_NOR_PP          0x02
#define ATH79_NOR_ERASE4K     0x20
#define ATH79_NOR_SECTOR_SIZE 0x1000  /* 4K, matches kernel erasesize */
#define ATH79_NOR_PAGE_SIZE   0x100   /* 256B page program boundary */

static void ath79_physmap_cs(ATH79SPIState *s, bool asserted)
{
    if (asserted == s->physmap_cs_asserted) {
        return;
    }
    s->physmap_cs_asserted = asserted;
    /* Drive CS0 (shared with the bit-bang path), active low; m25p80 resets its
     * command state machine on deassert, so each access is a complete frame. */
    if (s->cs_irq[0]) {
        if (asserted) {
            qemu_irq_lower(s->cs_irq[0]);
        } else {
            qemu_irq_raise(s->cs_irq[0]);
        }
    }
}

static uint64_t ath79_physmap_read(void *opaque, hwaddr addr, unsigned size)
{
    ATH79SPIState *s = opaque;
    uint64_t data = 0;
    unsigned i;

    if (addr >= s->flash_size) {
        /* Past the real part: return erased 0xFF instead of faulting. */
        return (size == 4) ? 0xFFFFFFFFULL :
               (size == 2) ? 0xFFFFULL : 0xFFULL;
    }

    ath79_physmap_cs(s, true);
    ssi_transfer(s->ssi, ATH79_NOR_READ);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (i = 0; i < size; i++) {
        /* big-endian guest: the byte at the lowest address is the MSB */
        data |= (uint64_t)ssi_transfer(s->ssi, 0x00) << (8 * (size - 1 - i));
    }
    ath79_physmap_cs(s, false);
    return data;
}

static void ath79_physmap_program(ATH79SPIState *s, uint32_t addr,
                                  const uint8_t *bytes, unsigned n)
{
    /* WRITE ENABLE must be its own frame. */
    ath79_physmap_cs(s, true);
    ssi_transfer(s->ssi, ATH79_NOR_WREN);
    ath79_physmap_cs(s, false);

    ath79_physmap_cs(s, true);
    ssi_transfer(s->ssi, ATH79_NOR_PP);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (unsigned i = 0; i < n; i++) {
        ssi_transfer(s->ssi, bytes[i]);
    }
    ath79_physmap_cs(s, false);
}

static void ath79_physmap_erase_sector(ATH79SPIState *s, uint32_t addr)
{
    ath79_physmap_cs(s, true);
    ssi_transfer(s->ssi, ATH79_NOR_WREN);
    ath79_physmap_cs(s, false);

    ath79_physmap_cs(s, true);
    ssi_transfer(s->ssi, ATH79_NOR_ERASE4K);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    ath79_physmap_cs(s, false);
}

static void ath79_physmap_write(void *opaque, hwaddr addr, uint64_t data,
                                unsigned size)
{
    ATH79SPIState *s = opaque;
    uint32_t cur = addr;
    unsigned remaining = size;
    unsigned off = 0;   /* byte offset within `data` (0 = addr, the MSB) */

    if (addr >= s->flash_size) {
        return;   /* past the real part; ignore */
    }

    /* NOR writes only clear bits, so a sector must be erased before its first
     * program; checked per chunk so a write crossing a sector boundary erases
     * the next sector too. */
    while (remaining) {
        uint32_t sector = cur >> 12;
        if (sector != s->physmap_erased_sector) {
            ath79_physmap_erase_sector(s, cur & ~(ATH79_NOR_SECTOR_SIZE - 1));
            s->physmap_erased_sector = sector;
        }

        /* Page program must not cross a 256-byte page boundary. */
        uint32_t page_avail =
            ATH79_NOR_PAGE_SIZE - (cur & (ATH79_NOR_PAGE_SIZE - 1));
        unsigned chunk = remaining < page_avail ? remaining : page_avail;
        uint8_t bytes[ATH79_NOR_PAGE_SIZE];
        for (unsigned i = 0; i < chunk; i++) {
            bytes[i] = (data >> (8 * (size - 1 - off))) & 0xff;
            off++;
        }
        ath79_physmap_program(s, cur, bytes, chunk);
        cur += chunk;
        remaining -= chunk;
    }
}

static const MemoryRegionOps ath79_physmap_ops = {
    .read  = ath79_physmap_read,
    .write = ath79_physmap_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static uint64_t ath79_spi_read(void *opaque, hwaddr addr, unsigned int size)
{
    ATH79SPIState *s = opaque;

    DB_PRINT("read addr=0x%" HWADDR_PRIx " size=%u\n", addr, size);

    if (s->fs & ATH79_SPI_FS_GPIO) {
        switch (addr) {
        case ATH79_SPI_FS:
            return s->fs;
        case ATH79_SPI_CTRL:
            return s->ctrl;
        case ATH79_SPI_IOC:
            return s->ioc;
        case ATH79_SPI_RDS:
            if (s->rds_count == 0 && s->tx_bit_pos > 0) {
                ath79_spi_flush_bits(s);
            }
            return s->rds_shift;
        default:
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: Bad offset in GPIO mode: 0x%" HWADDR_PRIx "\n",
                          __func__, addr);
        }
        return 0;
    } else {
        /* Direct mode: the 4KB register region overlays the physmap window at
         * the same base; reads beyond it hit the physmap region directly. */
        return ath79_physmap_read(s, addr, MIN(size, 4));
    }
}

static void ath79_spi_write(void *opaque, hwaddr addr,
                             uint64_t val64, unsigned int size)
{
    ATH79SPIState *s = opaque;
    uint32_t value = val64;

    DB_PRINT("write addr=0x%" HWADDR_PRIx " val=0x%08x size=%u\n",
             addr, value, size);

    switch (addr) {
    case ATH79_SPI_FS:
        s->fs = value;
        /* Leaving GPIO mode: flush pending bits first. */
        if (!(s->fs & ATH79_SPI_FS_GPIO)) {
            if (s->tx_bit_pos > 0) {
                ath79_spi_flush_bits(s);
            }
        }
        return;
    case ATH79_SPI_CTRL:
        s->ctrl = value;
        ath79_spi_update_xip_alias(s);
        return;
    case ATH79_SPI_IOC:
        if (s->fs & ATH79_SPI_FS_GPIO) {
            ath79_spi_ioc_write(s, value);
        } else {
            ath79_physmap_write(s, addr, val64, size);
        }
        return;
    case ATH79_SPI_RDS:
        if (s->fs & ATH79_SPI_FS_GPIO) {
            return;  /* RDS is read-only in GPIO mode */
        }
        ath79_physmap_write(s, addr, val64, size);
        return;
    default:
        if (s->fs & ATH79_SPI_FS_GPIO) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: Bad offset in GPIO mode: 0x%" HWADDR_PRIx "\n",
                          __func__, addr);
        } else {
            ath79_physmap_write(s, addr, val64, size);
        }
    }
}

static const MemoryRegionOps ath79_spi_ops = {
    .read = ath79_spi_read,
    .write = ath79_spi_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static const VMStateDescription vmstate_ath79_spi = {
    .name = TYPE_ATH79_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(fs, ATH79SPIState),
        VMSTATE_UINT32(ctrl, ATH79SPIState),
        VMSTATE_UINT32(ioc, ATH79SPIState),
        VMSTATE_UINT32(rds_shift, ATH79SPIState),
        VMSTATE_END_OF_LIST()
    }
};

static void ath79_spi_init(Object *obj)
{
    ATH79SPIState *s = ATH79_SPI(obj);
    DeviceState *dev = DEVICE(obj);

    s->xip_alias_mapped = false;
    s->flash_size = 16 * MiB;   /* default before machine overrides */
    s->physmap_erased_sector = ~0U;
    s->physmap_cs_asserted = false;

    /* MMIO region: 4KB register space, overlaid on the physmap window. */
    memory_region_init_io(&s->mmio, obj, &ath79_spi_ops, s,
                          TYPE_ATH79_SPI, ATH79_SPI_MMIO_SIZE);

    /* Memory-mapped flash window (region 1, mapped at 0x1F000000); every
     * access forwards to the m25p80 so both paths share one source of truth. */
    memory_region_init_io(&s->mmio_physmap, obj, &ath79_physmap_ops, s,
                          "ath79.flash-mmap", 16 * MiB);

    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio_physmap);

    /* CS GPIO outputs; the machine wires CS0 to the flash's "ssi-gpio-cs". */
    for (int i = 0; i < ATH79_SPI_NUM_CS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->cs_irq[i]);
    }

    s->ssi = ssi_create_bus(dev, "ssi");
}

static void ath79_spi_realize(DeviceState *dev, Error **errp)
{
    ATH79SPIState *s = ATH79_SPI(dev);

    /* XIP alias over the physmap window; realize runs after the
     * xip-base/xip-size properties have been applied. */
    memory_region_init_alias(&s->xip_alias, OBJECT(dev), "ath79.xip",
                             &s->mmio_physmap, 0, s->xip_size);

    ath79_spi_update_xip_alias(s);
}

static const Property ath79_spi_properties[] = {
    /* Real NOR size in bytes; caps the memory-mapped window. */
    DEFINE_PROP_UINT64("flash-size", ATH79SPIState, flash_size, 16 * MiB),
    /* XIP alias geometry (machine-specific). */
    DEFINE_PROP_UINT64("xip-base", ATH79SPIState, xip_base, 0x1FC00000),
    DEFINE_PROP_UINT64("xip-size", ATH79SPIState, xip_size, 4 * MiB),
};

static void ath79_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ath79_spi_realize;
    device_class_set_legacy_reset(dc, ath79_spi_reset);
    dc->vmsd = &vmstate_ath79_spi;
    device_class_set_props(dc, ath79_spi_properties);
}

static const TypeInfo ath79_spi_info = {
    .name          = TYPE_ATH79_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ATH79SPIState),
    .instance_init = ath79_spi_init,
    .class_init    = ath79_spi_class_init,
};

static void ath79_spi_register(void)
{
    type_register_static(&ath79_spi_info);
}

type_init(ath79_spi_register)
