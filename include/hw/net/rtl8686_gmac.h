/*
 * Realtek RTL8686 / RTL8198D GMAC Ethernet Controller Emulation
 *
 * Implements the RLE0787 register set used by the kernel's re8670 /
 * re8686_rtl9607c driver.  The GMAC acts as the CPU port of the
 * integrated RTL9607C switch; it has no external NIC — the data path
 * is:
 *   TX: guest DMA descriptors → switch_core_forward (CPU port)
 *   RX: switch_core cpu_rx callback → guest DMA ring
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RTL8686_GMAC_H
#define HW_RTL8686_GMAC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "net/net.h"
#include "system/physmem.h"

#define TYPE_RTL8686_GMAC "rtl8686-gmac"
OBJECT_DECLARE_SIMPLE_TYPE(RTL8686GMACState, RTL8686_GMAC)

#define RTL8686_GMAC_MMIO_SIZE  0x2000

/* RLE0787 register offsets (re8686_rtl9607c.h). */
#define RTL_GMAC_IMR           0x03c   /* 16-bit: interrupt mask */
#define RTL_GMAC_ISR           0x03e   /* 16-bit: interrupt status */
#define RTL_GMAC_IMR0          0x0d0
#define RTL_GMAC_IMR1          0x0d4
#define RTL_GMAC_ISR1          0x0d8

/* TX descriptor rings (5 rings, each 0x10 stride) */
#define RTL_GMAC_TXFDP(n)      (0x1300 + (n) * 0x10)
#define RTL_GMAC_TXCDO(n)      (0x1304 + (n) * 0x10)

/* RX descriptor ring */
#define RTL_GMAC_RXFDP         0x13f0
#define RTL_GMAC_RXCDO         0x13f4
#define RTL_GMAC_RXRINGSIZE    0x13f6
#define RTL_GMAC_RXCPU_DES_NUM 0x1430   /* EthrntRxCPU_Des_Num */
#define RTL_GMAC_IO_CMD        0x1434

/* MAC address registers */

/* Number of TX descriptor rings (the driver posts ring 1 for normal
 * traffic; rings 2-5 are reserved for priority queues). */
#define RTL_GMAC_TX_RINGS      5

/* TX descriptor bits (opts1, from re8686.h struct tx_info) */
#define RTL_TX_DESC_OWN        (1u << 31)   /* owned by NIC */
#define RTL_TX_DESC_RING_END   (1u << 30)
#define RTL_TX_DESC_FS         (1u << 29)   /* first segment */
#define RTL_TX_DESC_LS         (1u << 28)   /* last segment */
#define RTL_TX_DESC_LEN_M      0x1ffff      /* 17-bit length */

/* TX opts3: tx_portmask at bits 23-28 (which physical ports to send to) */
#define RTL_TX_OPTS3_PORTMASK_S  23
#define RTL_TX_OPTS3_PORTMASK_M  0x3f

/* RX descriptor bits (opts1, from re8686.h struct rx_info) */
#define RTL_RX_DESC_OWN        (1u << 31)   /* owned by NIC */
#define RTL_RX_DESC_RING_END   (1u << 30)
#define RTL_RX_DESC_FS         (1u << 29)   /* first segment */
#define RTL_RX_DESC_LS         (1u << 28)   /* last segment */
#define RTL_RX_DESC_LEN_M      0xfff        /* 12-bit length */

/* RX opts3: src_port_num at bits 27-31 (which switch port the frame
 * came from; drives the driver's eth0.X device selection). */
#define RTL_RX_OPTS3_SRCPORT_S  27
#define RTL_RX_OPTS3_SRCPORT_M  0x1f

/* Interrupt bits (ISR at 0x03e, 16-bit; see re8686.c RE8670_ISR_REGS) */
#define RTL_ISR_RX_OK          (1u << 0)
#define RTL_ISR_TOK            (1u << 6)   /* TX ok */
#define RTL_ISR_RER_OVF        (1u << 4)   /* RX error overflow */

/* Interrupt bits (ISR1 at 0x0d8, 32-bit) */
#define RTL_ISR1_RX            (1u << 0)   /* RX frame available */

/* IO_CMD bits (0x1434) */
#define RTL_IO_CMD_TX_POLL     (1u << 0)

/* IO_CMD1 bits (0x1438) */

/* Maximum frame size */
#define RTL_GMAC_MAX_FRAME     2048

/* FCS length (included in descriptor length, stripped by driver) */
#define RTL_GMAC_FCS_LEN       4

/* -----------------------------------------------------------------
 * DMA descriptor layout (in guest RAM, big-endian MIPS)
 *
 * The 5.10 GPL driver (re8686_rtl9607c.h) defines:
 *   dma_tx_desc { u32 opts1; u32 addr; u32 opts2; u32 opts3; u32 opts4; }
 *   dma_rx_desc { u32 opts1; u32 addr; u32 opts2; u32 opts3; }
 * ----------------------------------------------------------------- */
typedef struct RTL8686TxDesc {
    uint32_t opts1;     /* OWN|FS|LS|data_length */
    uint32_t addr;      /* buffer physical address */
    uint32_t opts2;     /* tx_portmask, cputag, svlan/cvlan action */
    uint32_t opts3;     /* reserved */
    uint32_t opts4;     /* reserved */
} RTL8686TxDesc;

typedef struct RTL8686RxDesc {
    uint32_t opts1;     /* OWN|FS|LS|data_length */
    uint32_t addr;      /* buffer physical address */
    uint32_t opts2;     /* unknown / reserved */
    uint32_t opts3;     /* src_port_num, internal_priority */
} RTL8686RxDesc;

/* -----------------------------------------------------------------
 * GMAC state structure
 * ----------------------------------------------------------------- */
struct RTL8686GMACState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq     irq;

    /* Flat register array (covers 0x000..0x1500, 4-byte slots). */
    uint8_t     *regs;
    hwaddr       reg_size;

    /* TX descriptor ring state (5 rings). */
    uint32_t tx_ring_base[RTL_GMAC_TX_RINGS];
    uint32_t tx_ring_pos[RTL_GMAC_TX_RINGS];
    bool     tx_ring_valid[RTL_GMAC_TX_RINGS];

    /* RX descriptor ring state. */
    uint32_t rx_ring_base;
    uint32_t rx_ring_pos;
    bool     rx_ring_valid;
    uint32_t rx_ring_size;       /* number of RX descriptors */
    uint32_t rx_des_num;         /* EthrntRxCPU_Des_Num value */

    /* Interrupt state. */
    uint32_t imr0, imr1;         /* IMR0/IMR1 masks */
    uint32_t isr1;               /* ISR1 pending bits (read-to-clear) */
    uint16_t imr;                /* 16-bit IMR */
    uint16_t isr;                /* 16-bit ISR */

    /* Connection to the switch core (CPU port). */
    struct SwitchCore *switch_core;
    uint8_t  cpu_port_id;
    uint8_t  rx_src_port;    /* src_port from the last cpu_rx call */
};

/* Called by the switch core to deliver a frame into the RX DMA ring.
 * src_port is the switch port the frame was received on; it is written
 * into the RX descriptor's opts3.src_port_num so the driver routes the
 * frame to the right eth0.X.  Signature matches SwitchCore.cpu_rx so it
 * can be wired directly as the CPU-port delivery callback. */
void rtl8686_gmac_cpu_receive(RTL8686GMACState *s, const uint8_t *buf,
                               size_t size, uint8_t src_port);

/* Helper: read a 32-bit BE word from guest RAM. */
static inline uint32_t rtl8686_ld_be32(hwaddr addr)
{
    uint32_t v;
    physical_memory_read(addr, &v, 4);
    return bswap32(v);
}

/* Helper: write a 32-bit BE word to guest RAM. */
static inline void rtl8686_st_be32(hwaddr addr, uint32_t val)
{
    uint32_t v = bswap32(val);
    physical_memory_write(addr, &v, 4);
}

#endif /* HW_RTL8686_GMAC_H */