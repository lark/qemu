/*
 * Cavium OCTEON SPI controller emulation (cavium,octeon-3010-spi)
 *
 * Window at phys 0x0001070000001000: CFG (+0x00), STS (+0x08) whose bit0 reads
 * 0 once a transfer completed, LEN (+0x10) with bit16 as the transfer trigger,
 * and the DAT cells (+0x80..+0xc8) that shift one flash byte each.  DAT is
 * forwarded to a real m25p80 on the SSI bus; the LEN `leavecs` bit controls CS
 * so multi-chunk page programs stay in one command.  m25p80 runs in 3-byte
 * address mode with nonvolatile-cfg=0x0FF3, matching the 9-byte Fast Read
 * frame the loader sends.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/ssi/octeon_spi.h"
#include "hw/ssi/ssi.h"
#include "hw/arbator/arbator-boot.h"
#include "migration/vmstate.h"

/* The stage-1.5 loader image lives at flash[OCTEON_LOADER_FLASH_OFF..].
 * The mask BootROM stages this region into the L2-as-RAM (CAR) window. */
#define OCTEON_LOADER_FLASH_OFF 0x10000u

/* The loader's Fast Read command frame is 9 bytes: opcode + 3-byte address
 * + 5 dummy bytes, after which m25p80 streams data. */

/* The boot stage-1 stub lives at flash[0..OCTEON_STUB_FLASH_SIZE) and is
 * linked at 0xffffffffc1000000.  Both c0 and c1 kseg2 windows resolve to
 * win1 base (phys 0x01000000). */
#define OCTEON_STUB_FLASH_OFF   0x00000u
#define OCTEON_STUB_FLASH_SIZE  0x2000u
#define OCTEON_VTABLE_SLOT_OFF  0x4f878u
#define OCTEON_VTABLE_STAGE_MIN 0x4f880u

/* Number of bytes m25p80 needs for the given opcode before it starts
 * streaming data (see m25p80 decode_*_cmd + nonvolatile-cfg=0x0FF3).
 * -1 = unknown: never pad, never stream. */
static int octeon_spi_required_frame(const OcteonSPIState *s, uint8_t op)
{
    switch (op) {
    case 0x0b:  /* Fast Read: opcode + addr-width + dummy.  4-byte addressing
                   (kernel-enable on a >16MB part) adds a 4th address byte:
                   3-byte mode = 1+3+5 = 9;  4-byte mode = 1+4+5 = 10. */
        return 9 + (s->addr_4byte ? 1 : 0);
    case 0x9f:  /* JEDEC ID read: opcode only */
        return 1;
    default:
        return -1;
    }
}

static void octeon_spi_set_cs(OcteonSPIState *s, bool asserted)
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

/*
 * DAT write: forward one command/address/dummy byte to the flash over SSI.
 *
 * The loader drives transfers through the LEN trigger: it writes the command
 * bytes into the DAT cells, then writes LEN (bit16 set) to fire the transfer,
 * then reads the data back from the same cells.  m25p80 owns the command
 * state machine (opcode, address, dummy cycles, read stream), so every byte
 * is simply forwarded.
 *
 *  - tx_burst tracks the current command's DAT write burst; it resets at each
 *    LEN trigger.  After a chunk whose leavecs was 0 m25p80 has left its command
 *    state, so the next DAT write asserts CS and starts a NEW command.  After a
 *    write chunk with leavecs=1 (tx_keepcs) CS stays low and the next burst
 *    continues the SAME command (page-program data).
 *  - bytes are forwarded verbatim; once a read command's frame is complete
 *    (cmd_len reaches octeon_spi_required_frame(opcode)) the flash is in
 *    STATE_READ and DAT reads stream data back.
 */
/* Opcodes that produce a data stream the driver reads back through the DAT
 * cells after a LEN trigger: JEDEC ID read (0x9f, opcode only, ID follows
 * immediately) and Fast Read (0x0b, 3-byte addr + dummy clocked on trigger). */
static bool octeon_spi_is_data_read(uint8_t op)
{
    return op == 0x9f || op == 0x0b;
}

/* Write/erase commands: the controller drives CS from the TX register's
 * `leavecs` bit.  A chunk with leavecs=0 releases CS so m25p80 latches and
 * executes the program/erase; leavecs=1 keeps CS low so the next chunk can
 * continue the SAME command (page-program's data currently spans several TX
 * bursts).  All other commands (reads, status reads) keep the streaming path. */
static bool octeon_spi_is_write_cmd(uint8_t op)
{
    switch (op) {
    case 0x02:  /* PAGE_PROGRAM */
    case 0x32:  /* PP_4B */
    case 0x06:  /* WRITE_ENABLE */
    case 0x01:  /* WRITE_STATUS / WRSR */
    case 0x20:  /* SECTOR_ERASE (4K) */
    case 0x21:  /* SECTOR_ERASE (3E / extended) */
    case 0x52:  /* BLOCK_ERASE (32K) */
    case 0xd8:  /* BLOCK_ERASE (64K) */
    case 0x60:  /* CHIP_ERASE */
    case 0xc7:  /* CHIP_ERASE */
        return true;
    default:
        return false;
    }
}

static void octeon_spi_dat_write(OcteonSPIState *s, hwaddr addr, uint64_t value)
{
    int req;
    uint8_t b = value & 0xff;

    /* RX phase of a data-read command: the driver fills the DAT cells to clock
     * the flash data out, then reads the cells back.  Forward each fill byte to
     * m25p80 (STATE_READ ignores MOSI) and capture the returned byte per cell.
     * Fill bytes are data, not commands: claiming one as an opcode re-parses
     * read data as an erase (0x60/0xC7 with WEL set wipes the whole part).  A
     * new command starts only after the read's CS release (read_done). */
    if (s->read_stream && !s->tx_burst && !s->read_done &&
        octeon_spi_is_data_read(s->opcode)) {
        unsigned idx = (addr - OCTEON_SPI_DAT) >> 3;
        s->rxbuf[MIN(idx, ARRAY_SIZE(s->rxbuf) - 1)] =
            ssi_transfer(s->ssi, b);
        s->rx_filled = true;
        s->cmd_len++;
        return;
    }

    if (!s->tx_burst) {
        if (s->tx_keepcs) {
            /* Continuation chunk of a multi-chunk write/erase command (e.g. the
             * page-program data frames): the previous TX release (leavecs=1) kept
             * CS low, so m25p80 is still executing the same command.  Do NOT
             * re-toggle CS (that would reset m25p80 and re-parse this data byte as
             * a fresh opcode such as CHIP/SECTOR_ERASE); just forward the byte. */
            s->tx_burst = true;
            s->tx_keepcs = false;
            ssi_transfer(s->ssi, b);
            s->cmd_len++;
            return;
        }
        /* New command after CS was released: assert CS (m25p80 already left its
         * command state when the previous chunk ended), then start the command. */
        octeon_spi_set_cs(s, false);
        octeon_spi_set_cs(s, true);
        s->cmd_len = 0;
        s->opcode = b;
        s->read_stream = false;
        s->read_done = false;
        s->rx_filled = false;
        s->opcode_pending = false;
        s->tx_burst = true;
        if (b == 0x00) {
            /* Kernel read bursts open with a leading 0x00 (controller dummy
             * clock).  Swallow it and claim the opcode from the next byte, so
             * m25p80 sees the real command instead of a bogus 0x00 (which would
             * never enter STATE_READ and make every read return 0xFF). */
            s->opcode_pending = true;
            return;
        }
    }

    /* If the real opcode was deferred past a swallowed 0x00 lead, claim it now. */
    if (s->opcode_pending) {
        s->opcode_pending = false;
        s->opcode = b;
        s->cmd_len = 0;
    }

    /* Track the kernel's 4-byte addressing mode switch (EN_4BYTE_ADDR 0xB7 /
     * EX_4BYTE_ADDR 0xE9), sent on a >16MB part so it can address past 16MB;
     * octeon_spi_required_frame() then uses the 10-byte Fast Read frame. */
    if (s->opcode == 0xb7) {
        s->addr_4byte = true;
    } else if (s->opcode == 0xe9) {
        s->addr_4byte = false;
    }

    ssi_transfer(s->ssi, b);
    s->cmd_len++;

    req = octeon_spi_required_frame(s, s->opcode);
    if (req > 0 && s->cmd_len >= req) {
        s->read_stream = true;
    }
}

static uint64_t octeon_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    OcteonSPIState *s = opaque;

    if (addr >= OCTEON_SPI_DAT && addr < OCTEON_SPI_DAT_END) {
        /* Data port.  During a JEDEC ID read the RX bytes were captured into
         * rxbuf by the TX-fill writes; serve them back here WITHOUT re-clocking
         * m25p80 (which would advance past the ID and yield all-zero reads).
         * Otherwise clock one byte back from the flash (low byte of cell). */
        uint8_t b;
        if (s->read_stream && s->rx_filled &&
            octeon_spi_is_data_read(s->opcode)) {
            /* Serve the RX bytes captured by the 0x00 fill writes for the
             * in-flight read command, without re-clocking m25p80. */
            unsigned idx = (addr - OCTEON_SPI_DAT) >> 3;
            b = s->rxbuf[MIN(idx, ARRAY_SIZE(s->rxbuf) - 1)];
        } else {
            /* Loader DriveRead path: clock one byte back from the flash. */
            b = ssi_transfer(s->ssi, 0x00);
        }
        return (uint64_t)b;
    }
    switch (addr) {
    case OCTEON_SPI_CFG:
        return s->cfg;
    case OCTEON_SPI_STS:
        /* Not busy (bit0 = 0): the loader's wait helper returns immediately. */
        return s->sts;
    default:
        return 0;
    }
}

static void octeon_spi_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    OcteonSPIState *s = opaque;

    if (addr >= OCTEON_SPI_DAT && addr < OCTEON_SPI_DAT_END) {
        octeon_spi_dat_write(s, addr, value);
        return;
    }
    switch (addr) {
    case OCTEON_SPI_CFG:
        s->cfg = value;
        break;
    case OCTEON_SPI_STS:
        break;
    case OCTEON_SPI_LEN: {
        /* TX register (CVMX_MPI_TX): every write is a transfer trigger carrying
         * leavecs (bit16), txnum (bits12:8) and totnum (bits4:0).  DAT bytes are
         * forwarded to m25p80 in real time, so only CS framing is handled here. */
        bool leavecs = (value >> 16) & 1u;

        if (octeon_spi_is_write_cmd(s->opcode)) {
            /* Write/erase: leavecs=1 keeps CS low for the next data chunk
             * (page-program); leavecs=0 ends the command and releases CS so
             * m25p80 latches and executes it. */
            s->tx_burst = false;
            s->tx_keepcs = leavecs;
            if (!leavecs) {
                octeon_spi_set_cs(s, false);
            }
        } else if (leavecs) {
            /* Read/status command: pad the frame to the length m25p80 needs
             * before it enters STATE_READ (the probe path sends only
             * opcode+address; the controller clocks the dummy cycles), then
             * stream the data back through the DAT cells. */
            int req = octeon_spi_required_frame(s, s->opcode);

            if (s->tx_burst && req > 0) {
                while (s->cmd_len < req) {
                    ssi_transfer(s->ssi, 0x00);
                    s->cmd_len++;
                }
                s->read_stream = (s->cmd_len >= req);
            }
            s->tx_burst = false;
        } else if (s->read_stream && octeon_spi_is_data_read(s->opcode)) {
            /* Totnum-only LEN ends the streaming read: release CS.  read_stream
             * stays set so pending DAT reads still serve the captured rxbuf; the
             * next DAT write opens a new command. */
            s->read_done = true;
            octeon_spi_set_cs(s, false);
        }
        break;
    }
    default:
        break;
    }
}

static const MemoryRegionOps octeon_spi_ops = {
    .read  = octeon_spi_read,
    .write = octeon_spi_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

/* =====================================================================
 * Internal flash read (used ONLY by the boot-ROM staging below).
 *
 * Octeon does NOT support SPI-flash XIP: the on-chip mask BootROM (not
 * modelled here) reads the boot SPI NOR through this controller and copies
 * flash[0..SIZE) into the L2-as-RAM window before jumping to it.  The
 * staging code needs those same flash bytes, so it reads them directly
 * over the controller's SSI bus (assert CS, Fast Read frame, clock the
 * data back) -- no memory-mapped flash window exists anywhere in the map.
 * The m25p80 child has already been held when the controller's reset
 * handler runs, so these reads return the real flash image bytes.
 * ===================================================================== */
#define OCT_NOR_READ       0x0b  /* FAST_READ (same frame the loader uses) */
#define OCT_NOR_READ_DUMMY 5     /* nonvolatile-cfg=0x0FF3 => 3 addr + 5 dummy */

static uint64_t octeon_spi_flash_read(OcteonSPIState *s, hwaddr addr,
                                      unsigned size)
{
    uint64_t data = 0;
    unsigned i;

    if (addr >= s->flash_size) {
        /* Past the real part: return erased 0xFF instead of faulting. */
        return (size == 4) ? 0xFFFFFFFFULL :
               (size == 2) ? 0xFFFFULL : 0xFFULL;
    }

    octeon_spi_set_cs(s, true);
    ssi_transfer(s->ssi, OCT_NOR_READ);
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
    for (i = 0; i < OCT_NOR_READ_DUMMY; i++) {
        ssi_transfer(s->ssi, 0x00);
    }
    for (i = 0; i < size; i++) {
        /* big-endian guest: the byte at the lowest address is the MSB */
        data |= (uint64_t)ssi_transfer(s->ssi, 0x00) << (8 * (size - 1 - i));
    }
    octeon_spi_set_cs(s, false);
    return data;
}

/* Copy `size` bytes of the boot flash at `flash_off` into the physical
 * window `dst` (SSI -> m25p80).  Mirrors the mask BootROM's stage-1 SPI read
 * of the boot NOR (Octeon has no SPI-flash XIP). */
static void octeon_spi_stage_copy(OcteonSPIState *s, hwaddr flash_off,
                                  hwaddr dst, uint32_t size)
{
    uint8_t buf[0x1000];
    uint32_t off = 0;

    while (off < size) {
        unsigned n = MIN(size - off, sizeof(buf));
        unsigned i;
        for (i = 0; i < (n & ~3u); i += 4) {
            uint64_t val = octeon_spi_flash_read(s, flash_off + off + i, 4);
            buf[i + 0] = (val >> 24) & 0xff;
            buf[i + 1] = (val >> 16) & 0xff;
            buf[i + 2] = (val >> 8) & 0xff;
            buf[i + 3] = (val >> 0) & 0xff;
        }
        for (; i < n; i++) {
            buf[i] = octeon_spi_flash_read(s, flash_off + off + i, 1) & 0xff;
        }
        arbator_boot_write(dst + off, buf, n);
        off += n;
    }
}

/*
 * boot-ROM staging.  Runs from this device's reset handler, which the
 * resettable machinery drives after the child m25p80 has been held, so every
 * read below fetches configured flash bytes through octeon_spi_flash_read().
 * Copies the boot flash into the on-chip windows like the mask BootROM.
 */
static void octeon_spi_bootrom_stage(OcteonSPIState *s)
{
    if (!s->stage_size && !s->stage_stub_size) {
        return;
    }

    /* Stage the stage-1 stub into win1 base (phys 0x01000000), the window
     * that both the c000 and c100 kseg2 aliases resolve to. */
    if (s->stage_stub_size) {
        octeon_spi_stage_copy(s, OCTEON_STUB_FLASH_OFF, s->stage_base[3],
                              s->stage_stub_size);
        info_report("Octeon: boot-ROM staged %u-byte stage-1 stub into "
                    "c100/win1 base (phys 0x%lx)",
                    s->stage_stub_size, (unsigned long)s->stage_base[3]);
    }

    /* Optionally pre-stage the stage-1.5 loader into the L2-as-RAM (CAR)
     * window (stage_base[1] = win1, phys 0x01000000). */
    if (s->stage_size) {
        octeon_spi_stage_copy(s, OCTEON_LOADER_FLASH_OFF, s->stage_base[1],
                              s->stage_size);
        /* Redirect the boot-device vtable slot[2] at win1+0x4f878 to the RAM
         * descriptor at 0xffffffffc00e0000 (phys 0x010e0000).  Patching win1
         * RAM rather than flash keeps the ROM's flash CRC check valid. */
        if (s->patch_vtable &&
            (s->stage_base[1] & 0xffffff) == 0 &&
            s->stage_size > OCTEON_VTABLE_STAGE_MIN) {
            static const uint8_t slot_patch[4] = { 0xc0, 0x0e, 0x00, 0x00 };
            arbator_boot_write(s->stage_base[1] + OCTEON_VTABLE_SLOT_OFF,
                               slot_patch, sizeof(slot_patch));
            info_report("Octeon: vtable slot[2] redirected to RAM descriptor "
                        "0xffffffffc00e0000 (phys 0x010e0000)");
        }
        info_report("Octeon: boot-ROM staged %u bytes into L2C CAR window "
                    "(phys 0x%lx)", s->stage_size,
                    (unsigned long)s->stage_base[1]);
    }
}

static void octeon_spi_reset(DeviceState *dev)
{
    OcteonSPIState *s = OCTEON_SPI(dev);

    s->cfg = 0;
    s->sts = 0;
    s->cs_asserted = false;
    s->read_stream = false;
    s->read_done = false;
    s->opcode = 0;
    s->cmd_len = 0;
    s->tx_burst = false;
    s->tx_keepcs = false;
    s->rx_filled = false;
    qemu_irq_raise(s->cs_irq);

    octeon_spi_bootrom_stage(s);
}

static void octeon_spi_init(Object *obj)
{
    OcteonSPIState *s = OCTEON_SPI(obj);
    DeviceState *dev = DEVICE(obj);

    memory_region_init_io(&s->mmio, obj, &octeon_spi_ops, s,
                          TYPE_OCTEON_SPI, OCTEON_SPI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);

    s->flash_size = 32 * 1024 * 1024;   /* w25q256 on the SSI bus (32MB) */

    /* Expose the CS GPIO IRQ output; the machine connects it to the flash's
     * "ssi-gpio-cs" input with sysbus_connect_irq(). */
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->cs_irq);

    /* Create SSI bus for flash communication */
    s->ssi = ssi_create_bus(dev, "ssi");
}

static const Property octeon_spi_properties[] = {
    DEFINE_PROP_UINT32("stage-loader-size", OcteonSPIState, stage_size, 0),
    DEFINE_PROP_UINT32("stage-stub-size", OcteonSPIState, stage_stub_size, 0),
    DEFINE_PROP_UINT64("stage-base-0", OcteonSPIState, stage_base[0], 0),
    DEFINE_PROP_UINT64("stage-base-1", OcteonSPIState, stage_base[1], 0),
    DEFINE_PROP_UINT64("stage-base-2", OcteonSPIState, stage_base[2], 0),
    DEFINE_PROP_UINT64("stage-base-3", OcteonSPIState, stage_base[3], 0),
    DEFINE_PROP_BOOL("patch-vtable", OcteonSPIState, patch_vtable, false),
};

static const VMStateDescription vmstate_octeon_spi = {
    .name = TYPE_OCTEON_SPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(cfg, OcteonSPIState),
        VMSTATE_UINT64(sts, OcteonSPIState),
        VMSTATE_BOOL(cs_asserted, OcteonSPIState),
        VMSTATE_BOOL(read_stream, OcteonSPIState),
        VMSTATE_BOOL(read_done, OcteonSPIState),
        VMSTATE_UINT8(opcode, OcteonSPIState),
        VMSTATE_INT32(cmd_len, OcteonSPIState),
        VMSTATE_BOOL(tx_burst, OcteonSPIState),
        VMSTATE_UINT32(stage_size, OcteonSPIState),
        VMSTATE_UINT64_ARRAY(stage_base, OcteonSPIState, 4),
        VMSTATE_END_OF_LIST()
    }
};

static void octeon_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_props(dc, octeon_spi_properties);
    dc->vmsd = &vmstate_octeon_spi;
    device_class_set_legacy_reset(dc, octeon_spi_reset);
}

static const TypeInfo octeon_spi_info = {
    .name          = TYPE_OCTEON_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(OcteonSPIState),
    .instance_init = octeon_spi_init,
    .class_init    = octeon_spi_class_init,
};

static void octeon_spi_register(void)
{
    type_register_static(&octeon_spi_info);
}

type_init(octeon_spi_register)
