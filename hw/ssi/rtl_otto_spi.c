/*
 * Realtek "Otto Gen 3" SPI-NOR Controller Emulation
 *
 * The RTL8198D MSDK U-Boot identifies its controller as "Otto SPI NOR
 * flash cntlr. Gen. 3" (see boot.stage1 strings).  Registers:
 *   SFCR   +0x04  configuration
 *   SFCSR  +0x08  control/status: bit31 = controller ready/responds,
 *                  bits[11:10] = tx/rx FIFO empty (both set when idle)
 *   SFDR   +0x0c  data (command/address in, read data out)
 * The stage1's probe waits for bit31 of SFCSR to be set, and its transfer
 * loop waits for bits[11:10]==3 before each word.  The flash backing is a
 * real m25p80 device on the SSI bus, backed by the flash image file.  The
 * physmap window @0x14000000 forwards every access to that same device.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/rtl_otto_spi.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"

/*
 * Drive the flash chip-select line.  CSB0 (SFCSR bit31) is active-low:
 *  - bit31 = 0 -> CS asserted  (qemu_irq_lower, transaction starts)
 *  - bit31 = 1 -> CS deasserted (qemu_irq_raise, transaction ends)
 * The m25p80 device resets its command state machine when CS is
 * deasserted, so a fresh command frame always begins with a clear slate.
 */
static void rtl_otto_spi_set_cs(RtlOttoSPIState *s, bool asserted)
{
    if (asserted == s->cs_asserted) {
        return;
    }
    s->cs_asserted = asserted;
    if (asserted) {
        qemu_irq_lower(s->cs_irq);
    } else {
        qemu_irq_raise(s->cs_irq);
    }
}

static uint64_t rtl_otto_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    RtlOttoSPIState *s = opaque;
    switch (addr) {
    case RTL_SPI_SFCR:
        return s->sfcr;
    case RTL_SPI_SFCSR:
        /*
         * MSDK stage1 SPI status handshake (boot.stage1):
         *  - CS assert/deassert waits (0x86c043c0) spin until
         *    (SFCSR & 0x08000C10) == 0x08000C10, i.e. RDY(27) + tx/rx
         *    FIFO-empty(11:10) + bit4 all set  -> idle = 0x08000C10.
         *  - ready wait (0x86c043e0) spins until
         *    (SFCSR & 0x08000010) == 0x08000010 (RDY(27)+bit4).
         *  - transfer trigger (0x86c0452c) spins until
         *    (SFCSR & 0xc00) != 0xc00, i.e. the FIFOs are NOT both empty
         *    once a transfer is triggered.
         * A SFCSR write triggers a transfer: the next read reports the
         * FIFOs busy (0x08000010), then reverts to idle (0x08000C10).
         */
        {
            uint32_t val = s->busy ? 0x08000010U : 0x08000C10U;
            s->busy = false;
            return val;
        }
    case RTL_SPI_SFDR:
        /*
         * SFDR is full-duplex: reading it clocks one byte out of the
         * flash (a don't-care 0x00) and returns the byte shifted back
         * in.  The m25p80 device advances its own command state machine,
         * handling JEDEC-ID/READ/status/... protocols.
         *
         * U-Boot's read path does `lw t8,SFDR; sw t8,..; lbu t8,..` on a
         * big-endian CPU, i.e. it extracts the byte from the TOP of the
         * 32-bit word (bits 31:24).  The SFDR write path likewise puts
         * the byte at bits 31:24 (U-Boot `sll t8,t8,0x18` before `sw
         * SFDR`).  So the read must return the byte in the MSB, otherwise
         * the lbu picks up a zero byte and the JEDEC/read data is lost.
         */
        s->sfd_out = ssi_transfer(s->ssi, 0x00);
        return (uint32_t)s->sfd_out << 24;
    default:
        return 0;
    }
}

static void rtl_otto_spi_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    RtlOttoSPIState *s = opaque;
    switch (addr) {
    case RTL_SPI_SFCR:
        s->sfcr = (uint32_t)val;
        break;
    case RTL_SPI_SFCSR:
        s->sfcsr = (uint32_t)val;
        /* Writing the control/status register triggers a transfer, so the
         * next status read reports the FIFOs busy (see rtl_otto_spi_read). */
        s->busy = true;
        /* The CSB0 bit (bit31, active low) drives the flash chip-select. */
        rtl_otto_spi_set_cs(s, !(val & 0x80000000U));
        break;
    case RTL_SPI_SFDR:
        /*
         * SFCSR LEN[29:28] selects how many bytes one SFDR access shifts
         * out: bytes = (LEN & 3) + 1 (0=1B, 2=3B 3-byte address, 3=4B).
         * Data is big-endian, shifted out MSB-first from the top of the
         * 32-bit word (byte i from bits 31-8i).  The kernel's norsf
         * driver sets LEN=2 for the 3-byte address word and LEN=0 for
         * single opcode/data bytes; U-Boot uses LEN=0 throughout.
         */
        {
            int n = ((s->sfcsr >> 28) & 0x3) + 1;
            uint32_t w = (uint32_t)val;
            for (int i = 0; i < n; i++) {
                uint8_t byte = (uint8_t)(w >> (24 - 8 * i));
                s->sfd_out = ssi_transfer(s->ssi, byte);
            }
        }
        break;
    default:
        break;
    }
}

static const MemoryRegionOps rtl_otto_spi_ops = {
    .read  = rtl_otto_spi_read,
    .write = rtl_otto_spi_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ===================================================================
 * physmap flash window -> SPI real-time forwarding
 *
 * The RTL8198D kernel's norsf driver exposes the SPI-NOR through two
 * independent paths ("dual backplane"):
 *   - a direct-mapped read window at phys 0x14000000 (kseg1 0x94000000)
 *     used for all reads (rootfs squashfs, kernel uImage, JFFS2 content);
 *   - the "Otto" SPI controller at 0x18001200 used for erase/program.
 * A RAM-backed window diverges from the SPI path after any write, so
 * JFFS2 changes made through the controller were never visible through
 * the window (and vice versa).
 *
 * To keep ONE source of truth, every physmap-window access is forwarded
 * to the m25p80 device on the SSI bus: assert CS, emit a standard
 * READ/PP/ERASE frame with the 3-byte big-endian address, shift the
 * payload, deassert CS.  m25p80 is backed by the flash image file, so
 * the controller path and this memory-mapped path see (and update) the
 * same bytes.
 * =================================================================== */
#define RTL_NOR_READ    0x03
#define RTL_NOR_WREN    0x06
#define RTL_NOR_PP      0x02
#define RTL_NOR_ERASE4K 0x20
#define RTL_NOR_SECTOR_SIZE 0x1000  /* 4K, matches kernel erasesize */
#define RTL_NOR_PAGE_SIZE    0x100  /* 256B page program boundary */

static void rtl_physmap_cs(RtlOttoSPIState *s, bool asserted)
{
    /* Forward via the same CS line the SPI controller drives.  m25p80
     * resets its command state machine on deassert, so every forwarded
     * access is a complete self-contained frame. */
    rtl_otto_spi_set_cs(s, asserted);
}

static uint64_t rtl_physmap_read(void *opaque, hwaddr addr, unsigned size)
{
    RtlOttoSPIState *s = opaque;
    uint64_t data = 0;
    unsigned i;

    if (addr >= s->flash_size) {
        /* Past the real part: the kernel probes a 64MB map, so return
         * erased 0xFF instead of faulting. */
        return (size == 4) ? 0xFFFFFFFFULL :
               (size == 2) ? 0xFFFFULL : 0xFFULL;
    }

    rtl_physmap_cs(s, true);
    ssi_transfer(s->ssi, RTL_NOR_READ);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (i = 0; i < size; i++) {
        /* big-endian guest: the byte at the lowest address is the MSB */
        data |= (uint64_t)ssi_transfer(s->ssi, 0x00) << (8 * (size - 1 - i));
    }
    rtl_physmap_cs(s, false);
    return data;
}

static void rtl_physmap_program(RtlOttoSPIState *s, uint32_t addr,
                                const uint8_t *bytes, unsigned n)
{
    /* WRITE ENABLE first, in its own frame. */
    rtl_physmap_cs(s, true);
    ssi_transfer(s->ssi, RTL_NOR_WREN);
    rtl_physmap_cs(s, false);

    /* PAGE PROGRAM: opcode + 3-byte address + payload. */
    rtl_physmap_cs(s, true);
    ssi_transfer(s->ssi, RTL_NOR_PP);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (unsigned i = 0; i < n; i++) {
        ssi_transfer(s->ssi, bytes[i]);
    }
    rtl_physmap_cs(s, false);
}

static void rtl_physmap_erase_sector(RtlOttoSPIState *s, uint32_t addr)
{
    rtl_physmap_cs(s, true);
    ssi_transfer(s->ssi, RTL_NOR_WREN);
    rtl_physmap_cs(s, false);

    rtl_physmap_cs(s, true);
    ssi_transfer(s->ssi, RTL_NOR_ERASE4K);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    rtl_physmap_cs(s, false);
}

static void rtl_physmap_write(void *opaque, hwaddr addr, uint64_t data,
                              unsigned size)
{
    RtlOttoSPIState *s = opaque;
    uint32_t cur = addr;
    unsigned remaining = size;
    unsigned off = 0;   /* byte offset within `data` (0 = addr, the MSB) */

    if (addr >= s->flash_size) {
        return;   /* past the real part; ignore */
    }

    /* Memory-mapped NOR writes only AND-clear bits, so a 4K sector must
     * be erased before its first program in this QEMU run.  Checked
     * per-chunk so an access that spans a sector boundary still erases
     * the new sector.  The only window writer is the kernel uImage
     * pre-load (sequential sectors). */
    while (remaining) {
        uint32_t sector = cur >> 12;
        if (sector != s->physmap_erased_sector) {
            rtl_physmap_erase_sector(s, cur & ~(RTL_NOR_SECTOR_SIZE - 1));
            s->physmap_erased_sector = sector;
        }

        /* Page program must not cross a 256-byte page boundary. */
        uint32_t page_avail = RTL_NOR_PAGE_SIZE - (cur & (RTL_NOR_PAGE_SIZE - 1));
        unsigned chunk = remaining < page_avail ? remaining : page_avail;
        uint8_t bytes[RTL_NOR_PAGE_SIZE];
        for (unsigned i = 0; i < chunk; i++) {
            bytes[i] = (data >> (8 * (size - 1 - off))) & 0xff;
            off++;
        }
        rtl_physmap_program(s, cur, bytes, chunk);
        cur += chunk;
        remaining -= chunk;
    }
}

static const MemoryRegionOps rtl_physmap_ops = {
    .read  = rtl_physmap_read,
    .write = rtl_physmap_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void rtl_otto_spi_reset(DeviceState *dev)
{
    RtlOttoSPIState *s = RTL_OTTO_SPI(dev);

    s->sfcr = 0;
    s->sfcsr = 0;
    s->sfd_out = 0;
    s->busy = false;
    s->physmap_erased_sector = ~0U;   /* nothing erased yet */

    /* CSB0 is active-low; hold it deasserted (high) until a transfer. */
    s->cs_asserted = false;
    qemu_irq_raise(s->cs_irq);
}

static void rtl_otto_spi_init(Object *obj)
{
    RtlOttoSPIState *s = RTL_OTTO_SPI(obj);
    DeviceState *dev = DEVICE(obj);

    s->physmap_erased_sector = ~0U;

    /* Register-space MMIO at the controller base. */
    memory_region_init_io(&s->mmio, obj, &rtl_otto_spi_ops, s,
                          TYPE_RTL_OTTO_SPI, RTL_OTTO_SPI_MMIO_SIZE);

    /* Memory-mapped flash window (physmap).  Every access is forwarded
     * to the m25p80 device over the SSI bus in real time, so the
     * memory-mapped path and the controller path share ONE source of
     * truth.  The machine maps it into system memory at 0x14000000 as
     * the second sysbus MMIO region. */
    memory_region_init_io(&s->mmio_physmap, obj, &rtl_physmap_ops, s,
                          "rtl.flash-mmap", RTL_OTTO_SPI_PHYSMAP_SIZE);

    /* Expose the register space (region 0) and the physmap window
     * (region 1) as standard sysbus MMIO. */
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio_physmap);

    /* Expose the CS GPIO IRQ output; the machine connects CS0 to the
     * flash's "ssi-gpio-cs" input with sysbus_connect_irq(). */
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->cs_irq);

    /* Create SSI bus for flash communication */
    s->ssi = ssi_create_bus(dev, "ssi");
}

static const Property rtl_otto_spi_properties[] = {
    /* Real NOR size in bytes; caps the memory-mapped window. */
    DEFINE_PROP_UINT64("flash-size", RtlOttoSPIState, flash_size, 16 * MiB),
};

static const VMStateDescription vmstate_rtl_otto_spi = {
    .name = TYPE_RTL_OTTO_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(sfcr, RtlOttoSPIState),
        VMSTATE_UINT32(sfcsr, RtlOttoSPIState),
        VMSTATE_UINT32(sfd_out, RtlOttoSPIState),
        VMSTATE_BOOL(busy, RtlOttoSPIState),
        VMSTATE_BOOL(cs_asserted, RtlOttoSPIState),
        VMSTATE_UINT32(physmap_erased_sector, RtlOttoSPIState),
        VMSTATE_END_OF_LIST()
    }
};

static void rtl_otto_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_rtl_otto_spi;
    device_class_set_legacy_reset(dc, rtl_otto_spi_reset);
    device_class_set_props(dc, rtl_otto_spi_properties);
}

static const TypeInfo rtl_otto_spi_info = {
    .name          = TYPE_RTL_OTTO_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RtlOttoSPIState),
    .instance_init = rtl_otto_spi_init,
    .class_init    = rtl_otto_spi_class_init,
};

static void rtl_otto_spi_register(void)
{
    type_register_static(&rtl_otto_spi_info);
}

type_init(rtl_otto_spi_register)
