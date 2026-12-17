/*
 * EcoNet SFC (SPI flash controller) and NFI DMA/ECC blocks for EN7523.
 *
 * The controller exposes manual OPFIFO/DFIFO, memory-mapped auto-read and
 * NFI AHB-master DMA paths over an SSI bus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_ECONET_SPI_H
#define HW_SSI_ECONET_SPI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define ECONET_SPI_MMIO_SIZE 0x140
#define ECONET_SPI_REG_SIZE  4
#define ECONET_SPI_NUM_REGS  (ECONET_SPI_MMIO_SIZE / ECONET_SPI_REG_SIZE)

#define ECONET_SPI_RDCTL_FSM      0x018
#define ECONET_SPI_OPFIFO_EMPTY   0x024
#define ECONET_SPI_OPFIFO_DATA    0x028
#define ECONET_SPI_OPFIFO_FULL    0x02c
#define ECONET_SPI_OPFIFO_KICK    0x030
#define ECONET_SPI_DFIFO_FULL     0x034
#define ECONET_SPI_DFIFO_DATA     0x038
#define ECONET_SPI_DFIFO_EMPTY    0x03c
#define ECONET_SPI_DFIFO_POP      0x040
#define ECONET_SPI_DFIFO_RDATA    0x044
#define ECONET_SPI_INTR_STATUS    0x090
#define ECONET_SPI_INTR_EN        0x094
#define ECONET_SPI_STRAP          0x114

/* INTR_STATUS/INTR_EN bit: a transfer completed. */
#define ECONET_SPI_INTR_DONE      0x0001

/*
 * Strap register: the driver computes ((strap ^ 2) >> 1) & 1 and expects 1
 * for a NOR flash, which is what value 1 gives.
 */
#define ECONET_SPI_STRAP_NOR      0x1

/* Manual mode descriptor fields. */
#define ECONET_SPI_OP_MASK        0x1f
#define ECONET_SPI_LEN_MASK       0x1ff
#define ECONET_SPI_OP_SHIFT       9

#define ECONET_SPI_OP_NOP         0x0
#define ECONET_SPI_OP_CS_LOW      0x1
#define ECONET_SPI_OP_CS_HIGH     0x2
#define ECONET_SPI_OP_TX          0x8
#define ECONET_SPI_OP_TX_CMD      0x10
#define ECONET_SPI_OP_RX          0xc

#define ECONET_SPI_OPFIFO_DEPTH   8
#define ECONET_SPI_FIFO_SIZE      512

/* NFI (SPI2NFI) DMA engine window, mapped 0x1000 above the SFC. */
#define ECONET_NFI_MMIO_SIZE      0x1000
#define ECONET_NFI_REG_SIZE       4
#define ECONET_NFI_NUM_REGS       (ECONET_NFI_MMIO_SIZE / ECONET_NFI_REG_SIZE)

#define ECONET_NFI_CNFG           0x000
#define ECONET_NFI_CON            0x008
#define ECONET_NFI_INTR           0x014
#define ECONET_NFI_STA            0x060
#define ECONET_NFI_FIFOSTA        0x064
#define ECONET_NFI_STRADDR        0x080
#define ECONET_NFI_MASTERSTA      0x224
#define ECONET_NFI_NOR_PROG_ADDR  0x52c
#define ECONET_NFI_NOR_RD_ADDR    0x534
#define ECONET_NFI_SNF_MISC_CTL2  0x53c
#define ECONET_NFI_SNF_STA_CTL1   0x550
#define ECONET_NFI_SNF_STA_CTL2   0x554
/* AHB burst length and NAND column offset, depending on the transfer type. */
#define ECONET_NFI_SNF_RD_LEN     0x510
/* NAND spare (FDM) area destination and source of a page transfer. */
#define ECONET_NFI_SNF_RD_FDM     0x514
#define ECONET_NFI_SNF_WR_FDM     0x528
/* NAND program length in bits [..8], i.e. written as value << 8. */
#define ECONET_NFI_SNF_PROG_LEN   0x524
/* NAND page number in bits [31:16]. */
#define ECONET_NFI_SNF_PAGE       0x538

/* CON bits: FIFO flush, reset, read and write triggers. */
#define ECONET_NFI_CON_RST        0x00000002
#define ECONET_NFI_CON_RD_TRIG    0x00000100
#define ECONET_NFI_CON_WR_TRIG    0x00000200

/*
 * Transfer configuration (NFI_CNFG).  The driver sets bit 0 with bit 1
 * selecting the direction, bits [14:12] the flash type (0 serial NOR,
 * 3/6 serial NAND program/read) and puts the command opcode in NFI_CMD.
 */
#define ECONET_NFI_CNFG_TYPE_MASK 0x00007000

/* INTR/INTR_EN bits. */
#define ECONET_NFI_INTR_RD_DONE   0x00000001
#define ECONET_NFI_INTR_WR_DONE   0x00000002
#define ECONET_NFI_INTR_RST_DONE  0x00000004
#define ECONET_NFI_INTR_ERASE_DONE 0x00000008
#define ECONET_NFI_INTR_BUSY_RET  0x00000010
#define ECONET_NFI_INTR_LOCK      0x00000020
#define ECONET_NFI_INTR_AHB_DONE  0x00000040
#define ECONET_NFI_INTR_W1C \
    (ECONET_NFI_INTR_RD_DONE | ECONET_NFI_INTR_WR_DONE | \
     ECONET_NFI_INTR_RST_DONE | ECONET_NFI_INTR_ERASE_DONE | \
     ECONET_NFI_INTR_BUSY_RET | ECONET_NFI_INTR_LOCK | \
     ECONET_NFI_INTR_AHB_DONE)

/* SNF_MISC_CTL2: read and program burst lengths in bytes. */
#define ECONET_NFI_RD_LEN_MASK    0x00001fff
#define ECONET_NFI_PROG_LEN_MASK  0x1fff0000
#define ECONET_NFI_PROG_LEN_SHIFT 16

/* Serial NOR opcodes used by the DMA path. */
#define ECONET_SPI_NOR_READ       0x0b
#define ECONET_SPI_NOR_PP         0x02
#define ECONET_SPI_NOR_WREN       0x06

/* Serial NAND opcodes used by the page transfer path. */
#define ECONET_SPI_NAND_PAGE_READ  0x13
#define ECONET_SPI_NAND_READ_CACHE 0x0b
#define ECONET_SPI_NAND_PROG_LOAD  0x02
#define ECONET_SPI_NAND_PROG_EXEC  0x10
#define ECONET_SPI_NAND_WREN       0x06

/*
 * ECC block, mapped one page above the NFI (separate devicetree node, but
 * the same controller).  Only the registers the vendor driver touches are
 * meaningful: the encode/decode configuration, the decode idle/done flags
 * and the per-sector correction status.  With no flash errors modelled the
 * correction status always reports "no error" (zero), which is what the
 * driver's success path expects.
 */
#define ECONET_ECC_MMIO_SIZE      0x150
#define ECONET_ECC_REG_SIZE       4
#define ECONET_ECC_NUM_REGS       (ECONET_ECC_MMIO_SIZE / ECONET_ECC_REG_SIZE)

#define ECONET_ECC_DEC_IDLE       0x10c   /* 0: decode engine idle */
#define ECONET_ECC_DEC_CORR0      0x114   /* sector 0..3 correction status */
#define ECONET_ECC_DEC_CORR1      0x118   /* sector 4..7 correction status */
#define ECONET_ECC_DEC_DONE       0x144   /* non-zero: decode finished */

/* Number of NAND sectors encoded in NFI_CON bits [15:12] (0 means one). */
#define ECONET_NFI_CON_SECTORS(con) \
    ((((con) >> 12) & 0xf) ? (((con) >> 12) & 0xf) : 1)

/* Spare area per NAND sector moved by the controller. */
#define ECONET_SPI_NAND_SPARE     0x200

#define TYPE_ECONET_SPI "econet-spi"
OBJECT_DECLARE_SIMPLE_TYPE(EconetSpiState, ECONET_SPI)

struct EconetSpiState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    MemoryRegion nfi_mmio;
    MemoryRegion ecc_mmio;
    SSIBus *ssi;
    qemu_irq cs_line;
    qemu_irq irq;

    uint32_t regs[ECONET_SPI_NUM_REGS];
    uint32_t nfi_regs[ECONET_NFI_NUM_REGS];
    uint32_t ecc_regs[ECONET_ECC_NUM_REGS];
    bool cs_asserted;

    /* OPFIFO holds packed descriptors until the engine can run them. */
    uint32_t opfifo[ECONET_SPI_OPFIFO_DEPTH];
    unsigned op_head;
    unsigned op_tail;

    uint8_t tx_fifo[ECONET_SPI_FIFO_SIZE];
    unsigned tx_head;
    unsigned tx_tail;

    uint8_t rx_fifo[ECONET_SPI_FIFO_SIZE];
    unsigned rx_head;
    unsigned rx_tail;
};

#endif /* HW_SSI_ECONET_SPI_H */
