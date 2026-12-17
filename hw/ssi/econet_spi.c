/*
 * EcoNet SFC (SPI flash controller) and its NFI DMA engine.
 *
 * See include/hw/ssi/econet_spi.h for the register contract.  Manual mode
 * is what the vendor NOR driver uses at run time.  Auto mode is served by
 * the SoC's memory-mapped flash window, so only the mode registers are
 * latched here.  The NFI block implements the serial-NOR DMA direction:
 * a read or program trigger moves one burst between guest memory and the
 * flash over the same SSI bus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/ssi/econet_spi.h"

/* Assert the interrupt line while it is enabled and pending. */
static void econet_spi_update_irq(EconetSpiState *s)
{
    bool pending = s->regs[ECONET_SPI_INTR_STATUS / ECONET_SPI_REG_SIZE] &
                   ECONET_SPI_INTR_DONE;
    bool enabled = s->regs[ECONET_SPI_INTR_EN / ECONET_SPI_REG_SIZE] &
                   ECONET_SPI_INTR_DONE;

    if (s->irq) {
        qemu_set_irq(s->irq, pending && enabled);
    }
}

static void econet_spi_update_cs(EconetSpiState *s, bool asserted)
{
    if (s->cs_asserted == asserted) {
        return;
    }
    s->cs_asserted = asserted;
    /* m25p80 style peripherals select on a low chip select line. */
    qemu_set_irq(s->cs_line, !asserted);
}

/*
 * Run queued descriptors as far as possible.  A transmit descriptor stays at
 * the head of the queue until its bytes have been written to the DFIFO,
 * because the guest fills the FIFO after the descriptor has been kicked.
 * OPFIFO_EMPTY reports that a descriptor has been accepted, not that its bus
 * transfer finished, which is what the vendor and mainline drivers expect.
 */
static void econet_spi_run(EconetSpiState *s)
{
    bool progressed = false;

    while (s->op_head != s->op_tail) {
        uint32_t entry = s->opfifo[s->op_head % ECONET_SPI_OPFIFO_DEPTH];
        unsigned op = (entry >> ECONET_SPI_OP_SHIFT) & ECONET_SPI_OP_MASK;
        unsigned len = entry & ECONET_SPI_LEN_MASK;
        unsigned i;

        switch (op) {
        case ECONET_SPI_OP_CS_LOW:
            econet_spi_update_cs(s, true);
            break;
        case ECONET_SPI_OP_CS_HIGH:
            econet_spi_update_cs(s, false);
            break;
        case ECONET_SPI_OP_TX:
        case ECONET_SPI_OP_TX_CMD:
            if (s->tx_tail - s->tx_head < len) {
                return;
            }
            for (i = 0; i < len; i++) {
                uint8_t byte = s->tx_fifo[s->tx_head++ %
                                           ECONET_SPI_FIFO_SIZE];
                ssi_transfer(s->ssi, byte);
            }
            break;
        case ECONET_SPI_OP_RX:
            if (s->rx_tail - s->rx_head + len > ECONET_SPI_FIFO_SIZE) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: DFIFO overflow\n",
                              __func__);
                return;
            }
            for (i = 0; i < len; i++) {
                s->rx_fifo[s->rx_tail++ % ECONET_SPI_FIFO_SIZE] =
                    ssi_transfer(s->ssi, 0);
            }
            break;
        case ECONET_SPI_OP_NOP:
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "%s: unhandled op 0x%x len %u\n",
                          __func__, op, len);
            break;
        }
        s->op_head++;
        progressed = true;
    }

    if (progressed) {
        /* Manual FIFO traffic is polled, it does not raise the interrupt. */
        econet_spi_update_irq(s);
    }
}

/* ---- NFI DMA engine ---------------------------------------------------- */

static uint32_t econet_spi_nfi_reg(EconetSpiState *s, hwaddr offset)
{
    return s->nfi_regs[offset / ECONET_NFI_REG_SIZE];
}

static void econet_spi_nfi_set(EconetSpiState *s, hwaddr offset,
                               uint32_t value)
{
    s->nfi_regs[offset / ECONET_NFI_REG_SIZE] = value;
}

static void econet_spi_nfi_cs(EconetSpiState *s, bool asserted)
{
    econet_spi_update_cs(s, asserted);
}

static void econet_spi_nfi_send_addr(EconetSpiState *s, uint32_t addr)
{
    ssi_transfer(s->ssi, (addr >> 16) & 0xff);
    ssi_transfer(s->ssi, (addr >> 8) & 0xff);
    ssi_transfer(s->ssi, addr & 0xff);
}

static void econet_spi_nfi_read(EconetSpiState *s)
{
    uint32_t len = econet_spi_nfi_reg(s, ECONET_NFI_SNF_RD_LEN) & 0xffff;
    uint32_t addr = econet_spi_nfi_reg(s, ECONET_NFI_NOR_RD_ADDR) & 0xffffff;
    uint32_t dst = econet_spi_nfi_reg(s, ECONET_NFI_STRADDR);
    g_autofree uint8_t *buf = NULL;
    unsigned i;

    if (!len) {
        len = econet_spi_nfi_reg(s, ECONET_NFI_SNF_MISC_CTL2) &
              ECONET_NFI_RD_LEN_MASK;
    }
    if (len == 0) {
        return;
    }

    buf = g_malloc(len);
    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NOR_READ);
    econet_spi_nfi_send_addr(s, addr);
    ssi_transfer(s->ssi, 0);            /* one dummy cycle */
    for (i = 0; i < len; i++) {
        buf[i] = ssi_transfer(s->ssi, 0);
    }
    econet_spi_nfi_cs(s, false);

    address_space_write(&address_space_memory, dst, MEMTXATTRS_UNSPECIFIED,
                        buf, len);
}

static void econet_spi_nfi_write(EconetSpiState *s)
{
    uint32_t len = (econet_spi_nfi_reg(s, ECONET_NFI_SNF_PROG_LEN) >> 8) &
                   0xffff;
    uint32_t addr = econet_spi_nfi_reg(s, ECONET_NFI_NOR_PROG_ADDR) & 0xffffff;
    uint32_t src = econet_spi_nfi_reg(s, ECONET_NFI_STRADDR);
    g_autofree uint8_t *buf = NULL;
    unsigned i;

    if (!len) {
        len = (econet_spi_nfi_reg(s, ECONET_NFI_SNF_MISC_CTL2) &
               ECONET_NFI_PROG_LEN_MASK) >> ECONET_NFI_PROG_LEN_SHIFT;
    }
    if (len == 0) {
        return;
    }

    buf = g_malloc(len);
    address_space_read(&address_space_memory, src, MEMTXATTRS_UNSPECIFIED,
                       buf, len);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NOR_WREN);
    econet_spi_nfi_cs(s, false);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NOR_PP);
    econet_spi_nfi_send_addr(s, addr);
    for (i = 0; i < len; i++) {
        ssi_transfer(s->ssi, buf[i]);
    }
    econet_spi_nfi_cs(s, false);
}

/*
 * Length of a NAND page transfer.  The controller moves
 * (page data + 0x200 spare) per sector as one burst, which the driver writes
 * to SNF_MISC_CTL2: bits [12:0] for a read, bits [28:16] for a program.
 */
static uint32_t econet_spi_nfi_nand_len(EconetSpiState *s, bool write)
{
    uint32_t ctl2 = econet_spi_nfi_reg(s, ECONET_NFI_SNF_MISC_CTL2);

    return write ? ((ctl2 & ECONET_NFI_PROG_LEN_MASK) >>
                    ECONET_NFI_PROG_LEN_SHIFT)
                 : (ctl2 & ECONET_NFI_RD_LEN_MASK);
}

/* Split a burst into the page data and the spare (FDM) area. */
static void econet_spi_nfi_nand_split(EconetSpiState *s, uint32_t len,
                                      uint32_t *main_len, uint32_t *spare)
{
    uint32_t sectors =
        ECONET_NFI_CON_SECTORS(econet_spi_nfi_reg(s, ECONET_NFI_CON));

    *spare = ECONET_SPI_NAND_SPARE * sectors;
    if (*spare >= len) {
        *spare = 0;
        *main_len = len;
    } else {
        *main_len = len - *spare;
    }
}

/*
 * Read one NAND page: page read into the cache, then a read from cache.
 * The device busy time is not modelled; the cache read follows at once.
 */
static void econet_spi_nfi_nand_read(EconetSpiState *s)
{
    uint32_t len = econet_spi_nfi_nand_len(s, false);
    uint32_t page = econet_spi_nfi_reg(s, ECONET_NFI_SNF_PAGE) >> 16;
    uint32_t col = econet_spi_nfi_reg(s, ECONET_NFI_SNF_RD_LEN) & 0xffff;
    uint32_t main_dst = econet_spi_nfi_reg(s, ECONET_NFI_STRADDR);
    uint32_t fdm_dst = econet_spi_nfi_reg(s, ECONET_NFI_SNF_RD_FDM);
    uint32_t main_len;
    uint32_t spare;
    g_autofree uint8_t *buf = NULL;
    unsigned i;

    if (!len) {
        return;
    }
    econet_spi_nfi_nand_split(s, len, &main_len, &spare);
    buf = g_malloc(len);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NAND_PAGE_READ);
    econet_spi_nfi_send_addr(s, page);
    econet_spi_nfi_cs(s, false);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NAND_READ_CACHE);
    ssi_transfer(s->ssi, (col >> 8) & 0xff);
    ssi_transfer(s->ssi, col & 0xff);
    ssi_transfer(s->ssi, 0);            /* one dummy cycle */
    for (i = 0; i < len; i++) {
        buf[i] = ssi_transfer(s->ssi, 0);
    }
    econet_spi_nfi_cs(s, false);

    address_space_write(&address_space_memory, main_dst,
                        MEMTXATTRS_UNSPECIFIED, buf, main_len);
    if (spare && fdm_dst) {
        address_space_write(&address_space_memory, fdm_dst,
                            MEMTXATTRS_UNSPECIFIED, buf + main_len, spare);
    }
}

/* Program one NAND page: load main and spare data, then execute. */
static void econet_spi_nfi_nand_write(EconetSpiState *s)
{
    uint32_t len = econet_spi_nfi_nand_len(s, true);
    uint32_t page = econet_spi_nfi_reg(s, ECONET_NFI_SNF_PAGE) >> 16;
    uint32_t col = econet_spi_nfi_reg(s, ECONET_NFI_SNF_RD_LEN) & 0xffff;
    uint32_t main_src = econet_spi_nfi_reg(s, ECONET_NFI_STRADDR);
    uint32_t fdm_src = econet_spi_nfi_reg(s, ECONET_NFI_SNF_WR_FDM);
    uint32_t main_len;
    uint32_t spare;
    g_autofree uint8_t *buf = NULL;
    unsigned i;

    if (!len) {
        return;
    }
    econet_spi_nfi_nand_split(s, len, &main_len, &spare);
    buf = g_malloc(len);

    address_space_read(&address_space_memory, main_src,
                       MEMTXATTRS_UNSPECIFIED, buf, main_len);
    if (spare && fdm_src) {
        address_space_read(&address_space_memory, fdm_src,
                           MEMTXATTRS_UNSPECIFIED, buf + main_len, spare);
    }

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NAND_WREN);
    econet_spi_nfi_cs(s, false);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NAND_PROG_LOAD);
    ssi_transfer(s->ssi, (col >> 8) & 0xff);
    ssi_transfer(s->ssi, col & 0xff);
    for (i = 0; i < len; i++) {
        ssi_transfer(s->ssi, buf[i]);
    }
    econet_spi_nfi_cs(s, false);

    econet_spi_nfi_cs(s, true);
    ssi_transfer(s->ssi, ECONET_SPI_NAND_PROG_EXEC);
    econet_spi_nfi_send_addr(s, page);
    econet_spi_nfi_cs(s, false);
}

/*
 * Run one AHB transfer.  The block is a flat AHB master: the guest programs
 * the length, address and STRADDR registers, and the transfer is signalled
 * through AHB_DONE.  The flash type field selects serial NOR or the serial
 * NAND page path.
 */
static void econet_spi_nfi_transfer(EconetSpiState *s, bool write)
{
    uint32_t cnfg = econet_spi_nfi_reg(s, ECONET_NFI_CNFG);

    if (cnfg & ECONET_NFI_CNFG_TYPE_MASK) {
        if (write) {
            econet_spi_nfi_nand_write(s);
        } else {
            econet_spi_nfi_nand_read(s);
        }
    } else if (write) {
        econet_spi_nfi_write(s);
    } else {
        econet_spi_nfi_read(s);
    }
}

static uint64_t econet_spi_nfi_read_mmio(void *opaque, hwaddr offset,
                                         unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    switch (offset) {
    case ECONET_NFI_STA:
    case ECONET_NFI_FIFOSTA:
    case ECONET_NFI_MASTERSTA:
        /* Always ready, no FIFO or AHB stall. */
        return 0;
    default:
        break;
    }

    if (offset >= ECONET_NFI_MMIO_SIZE ||
        (offset & (ECONET_NFI_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    return econet_spi_nfi_reg(s, offset);
}

static void econet_spi_nfi_write_mmio(void *opaque, hwaddr offset,
                                      uint64_t value, unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    if (offset >= ECONET_NFI_MMIO_SIZE ||
        (offset & (ECONET_NFI_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    switch (offset) {
    case ECONET_NFI_CON:
        if (value & ECONET_NFI_CON_RST) {
            memset(s->nfi_regs, 0, sizeof(s->nfi_regs));
            econet_spi_nfi_set(s, ECONET_NFI_INTR,
                               ECONET_NFI_INTR_RST_DONE);
            return;
        }
        econet_spi_nfi_set(s, ECONET_NFI_CON,
                           value & ~(ECONET_NFI_CON_RD_TRIG |
                                     ECONET_NFI_CON_WR_TRIG));
        if (value & ECONET_NFI_CON_RD_TRIG) {
            econet_spi_nfi_transfer(s, false);
            econet_spi_nfi_set(s, ECONET_NFI_INTR,
                               econet_spi_nfi_reg(s, ECONET_NFI_INTR) |
                               ECONET_NFI_INTR_RD_DONE |
                               ECONET_NFI_INTR_AHB_DONE);
            econet_spi_nfi_set(s, ECONET_NFI_SNF_STA_CTL1,
                               (1u << 25) | (1u << 26));
        }
        if (value & ECONET_NFI_CON_WR_TRIG) {
            econet_spi_nfi_transfer(s, true);
            econet_spi_nfi_set(s, ECONET_NFI_INTR,
                               econet_spi_nfi_reg(s, ECONET_NFI_INTR) |
                               ECONET_NFI_INTR_WR_DONE |
                               ECONET_NFI_INTR_AHB_DONE);
            econet_spi_nfi_set(s, ECONET_NFI_SNF_STA_CTL1,
                               (1u << 25) | (1u << 26));
        }
        return;
    case ECONET_NFI_INTR:
        econet_spi_nfi_set(s, ECONET_NFI_INTR,
                           econet_spi_nfi_reg(s, ECONET_NFI_INTR) &
                           ~(value & ECONET_NFI_INTR_W1C));
        return;
    case ECONET_NFI_SNF_STA_CTL1:
    case ECONET_NFI_SNF_STA_CTL2:
        /* The flash engine status bits are write-1-to-clear. */
        econet_spi_nfi_set(s, offset,
                           econet_spi_nfi_reg(s, offset) & ~value);
        return;
    default:
        econet_spi_nfi_set(s, offset, value);
        return;
    }
}

static const MemoryRegionOps econet_spi_nfi_ops = {
    .read = econet_spi_nfi_read_mmio,
    .write = econet_spi_nfi_write_mmio,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ---- ECC block --------------------------------------------------------- */

static uint64_t econet_spi_ecc_read_mmio(void *opaque, hwaddr offset,
                                         unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    if (offset >= ECONET_ECC_MMIO_SIZE ||
        (offset & (ECONET_ECC_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return 0;
    }

    switch (offset) {
    case ECONET_ECC_DEC_IDLE:
        /* The decode engine is always idle. */
        return 0;
    case ECONET_ECC_DEC_DONE:
        /* A decode started by the NFI has always finished. */
        return 1;
    case ECONET_ECC_DEC_CORR0:
    case ECONET_ECC_DEC_CORR1:
        /* No bit errors are injected, so every sector decoded cleanly. */
        return 0;
    default:
        return s->ecc_regs[offset / ECONET_ECC_REG_SIZE];
    }
}

static void econet_spi_ecc_write_mmio(void *opaque, hwaddr offset,
                                      uint64_t value, unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    if (offset >= ECONET_ECC_MMIO_SIZE ||
        (offset & (ECONET_ECC_REG_SIZE - 1))) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad offset 0x%" HWADDR_PRIx "\n",
                      __func__, offset);
        return;
    }

    s->ecc_regs[offset / ECONET_ECC_REG_SIZE] = value;
}

static const MemoryRegionOps econet_spi_ecc_ops = {
    .read = econet_spi_ecc_read_mmio,
    .write = econet_spi_ecc_write_mmio,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ---- SFC register interface -------------------------------------------- */

static uint64_t econet_spi_read(void *opaque, hwaddr offset, unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    switch (offset) {
    case ECONET_SPI_RDCTL_FSM:
        /* The read engine is always idle. */
        return 0;
    case ECONET_SPI_OPFIFO_EMPTY:
        /* Descriptors are consumed as soon as they are kicked. */
        return 1;
    case ECONET_SPI_OPFIFO_FULL:
        /* A descriptor waiting for DFIFO data keeps its slot occupied. */
        return s->op_tail - s->op_head >= ECONET_SPI_OPFIFO_DEPTH;
    case ECONET_SPI_DFIFO_FULL:
        return s->tx_tail - s->tx_head >= ECONET_SPI_FIFO_SIZE;
    case ECONET_SPI_DFIFO_EMPTY:
        return s->rx_head == s->rx_tail;
    case ECONET_SPI_DFIFO_RDATA:
        if (s->rx_head == s->rx_tail) {
            return 0;
        }
        return s->rx_fifo[s->rx_head % ECONET_SPI_FIFO_SIZE];
    default:
        break;
    }

    if (offset >= ECONET_SPI_MMIO_SIZE ||
        (offset & (ECONET_SPI_REG_SIZE - 1))) {
        return 0;
    }
    return s->regs[offset / ECONET_SPI_REG_SIZE];
}

static void econet_spi_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    EconetSpiState *s = ECONET_SPI(opaque);

    switch (offset) {
    case ECONET_SPI_OPFIFO_DATA:
        if (s->op_tail - s->op_head >= ECONET_SPI_OPFIFO_DEPTH) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: OPFIFO overflow\n", __func__);
            return;
        }
        s->opfifo[s->op_tail++ % ECONET_SPI_OPFIFO_DEPTH] = value;
        return;
    case ECONET_SPI_OPFIFO_KICK:
        econet_spi_run(s);
        return;
    case ECONET_SPI_DFIFO_DATA:
        if (s->tx_tail - s->tx_head == ECONET_SPI_FIFO_SIZE) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: DFIFO overflow\n", __func__);
            return;
        }
        s->tx_fifo[s->tx_tail++ % ECONET_SPI_FIFO_SIZE] = value;
        econet_spi_run(s);
        return;
    case ECONET_SPI_DFIFO_POP:
        if ((value & 1) && s->rx_head != s->rx_tail) {
            s->rx_head++;
        }
        return;
    case ECONET_SPI_INTR_STATUS:
        s->regs[offset / ECONET_SPI_REG_SIZE] &=
            ~(value & ECONET_SPI_INTR_DONE);
        econet_spi_update_irq(s);
        return;
    case ECONET_SPI_INTR_EN:
        s->regs[offset / ECONET_SPI_REG_SIZE] = value & ECONET_SPI_INTR_DONE;
        econet_spi_update_irq(s);
        return;
    default:
        break;
    }

    if (offset < ECONET_SPI_MMIO_SIZE &&
        !(offset & (ECONET_SPI_REG_SIZE - 1))) {
        s->regs[offset / ECONET_SPI_REG_SIZE] = value;
    }
}

static const MemoryRegionOps econet_spi_ops = {
    .read = econet_spi_read,
    .write = econet_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void econet_spi_reset(DeviceState *dev)
{
    EconetSpiState *s = ECONET_SPI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->nfi_regs, 0, sizeof(s->nfi_regs));
    memset(s->ecc_regs, 0, sizeof(s->ecc_regs));
    /* Strap register: select SPI NOR over SPI NAND. */
    s->regs[ECONET_SPI_STRAP / ECONET_SPI_REG_SIZE] = ECONET_SPI_STRAP_NOR;
    s->op_head = s->op_tail = 0;
    s->tx_head = s->tx_tail = 0;
    s->rx_head = s->rx_tail = 0;
    s->cs_asserted = false;
    if (s->cs_line) {
        qemu_set_irq(s->cs_line, 1);
    }
    if (s->irq) {
        qemu_set_irq(s->irq, 0);
    }
}

static void econet_spi_realize(DeviceState *dev, Error **errp)
{
    EconetSpiState *s = ECONET_SPI(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &econet_spi_ops, s,
                          TYPE_ECONET_SPI, ECONET_SPI_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);

    memory_region_init_io(&s->nfi_mmio, OBJECT(dev), &econet_spi_nfi_ops, s,
                          TYPE_ECONET_SPI ".nfi", ECONET_NFI_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->nfi_mmio);

    memory_region_init_io(&s->ecc_mmio, OBJECT(dev), &econet_spi_ecc_ops, s,
                          TYPE_ECONET_SPI ".ecc", ECONET_ECC_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->ecc_mmio);

    qdev_init_gpio_out(dev, &s->cs_line, 1);
    sysbus_init_irq(sbd, &s->irq);

    s->ssi = ssi_create_bus(dev, "ssi");
}

static int econet_spi_post_load(void *opaque, int version_id)
{
    EconetSpiState *s = opaque;

    if (s->cs_line) {
        qemu_set_irq(s->cs_line, !s->cs_asserted);
    }
    econet_spi_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_econet_spi = {
    .name = TYPE_ECONET_SPI,
    .version_id = 2,
    .minimum_version_id = 1,
    .post_load = econet_spi_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, EconetSpiState, ECONET_SPI_NUM_REGS),
        VMSTATE_UINT32_ARRAY(nfi_regs, EconetSpiState, ECONET_NFI_NUM_REGS),
        VMSTATE_UINT32_ARRAY_V(ecc_regs, EconetSpiState,
                               ECONET_ECC_NUM_REGS, 2),
        VMSTATE_UINT32_ARRAY(opfifo, EconetSpiState, ECONET_SPI_OPFIFO_DEPTH),
        VMSTATE_UINT32(op_head, EconetSpiState),
        VMSTATE_UINT32(op_tail, EconetSpiState),
        VMSTATE_UINT8_ARRAY(tx_fifo, EconetSpiState, ECONET_SPI_FIFO_SIZE),
        VMSTATE_UINT32(tx_head, EconetSpiState),
        VMSTATE_UINT32(tx_tail, EconetSpiState),
        VMSTATE_UINT8_ARRAY(rx_fifo, EconetSpiState, ECONET_SPI_FIFO_SIZE),
        VMSTATE_UINT32(rx_head, EconetSpiState),
        VMSTATE_UINT32(rx_tail, EconetSpiState),
        VMSTATE_BOOL(cs_asserted, EconetSpiState),
        VMSTATE_END_OF_LIST()
    }
};

static void econet_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = econet_spi_realize;
    device_class_set_legacy_reset(dc, econet_spi_reset);
    dc->vmsd = &vmstate_econet_spi;
    /* The flash controller only makes sense on the board's SSI bus. */
    dc->user_creatable = false;
    dc->desc = "EcoNet EN7523 SFC (manual, auto and SNFI DMA modes)";
}

static const TypeInfo econet_spi_info = {
    .name          = TYPE_ECONET_SPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(EconetSpiState),
    .class_init    = econet_spi_class_init,
};

static void econet_spi_register_types(void)
{
    type_register_static(&econet_spi_info);
}

type_init(econet_spi_register_types)
