/*
 * EcoNet EN7523 frame-engine MDIO window driving the RTL8367SC switch.
 *
 * The vendor ethernet driver reaches the switch through two registers of
 * the frame-engine block:
 *
 *   0xf01c  MDIO command/data.  Writing it with bit 31 set launches a
 *           Clause-22 transaction:
 *             [31]     start/busy (cleared by the model when done)
 *             [29:25]  register number
 *             [24:20]  PHY address
 *             [19:16]  opcode (5 = write, 9 = read)
 *             [15:0]   write data / read result
 *   0xfffc  MDIO status / switch signature.  Bit 31 is the busy flag of a
 *           transaction in flight (clear when the engine is idle), and bits
 *           [30:16] carry the internal-switch signature 0x7530.  The vendor
 *           detect_switch() compares bits [31:16] against 0x7530 << 16 and,
 *           when they match, drives the embedded switch core instead of
 *           probing an external one over the p-bus.
 *
 * The switch itself is reached with the RTL8367 "P-bus" protocol: the
 * address is split into a page (register 31) and a 32-bit word whose low
 * and high halves are read/written through MDIO registers 0..15 and 16.
 * The register image is the shared rtl8370m switch framework, so the ARM
 * board reuses the same write-after-read consistent model as the MIPS one.
 *
 * PHY accesses to addresses other than 0 are answered by a small per-PHY
 * register file that mimics the Realtek 2.5G PHYs: the standard Clause-22
 * registers identify an RTL8226-class PHY, register 31 selects a page and
 * registers 13/14 implement the Realtek MMD indirect window.  Addresses
 * that carry no PHY read as 0xffff, which is what the driver expects for
 * an empty MDIO slot.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_ECONET_SWITCH_H
#define HW_NET_ECONET_SWITCH_H

#include "hw/core/sysbus.h"
#include "hw/net/rtl8370m.h"
#include "hw/net/switch_core.h"
#include "qom/object.h"

#define ECONET_SWITCH_MMIO_SIZE   0x10000

#define ECONET_FE_MDIO_CTRL       0xf01c
#define ECONET_FE_MDIO_STATUS     0xfffc
#define ECONET_FE_MAC_TBL_CTRL    0x8080
#define ECONET_FE_MAC_TBL_BUSY    0x8000
/* PPE SRAM/flow-table command register, also used to store staging entries. */
#define ECONET_FE_PPE_SRAM_CTRL   0x0f1c
#define ECONET_FE_IFC_CMD         0x0204
#define ECONET_FE_MC_VLAN_CMD     0x2104
/* DSCP table update control word, relative to a frame-engine instance. */
#define ECONET_FE_DSCP_CTRL       0x1000

/* TRTCM config registers: base + 4 for each of the four shaping queues. */
#define ECONET_FE_TRTCM_CFG0      0x0074
#define ECONET_FE_TRTCM_CFG1      0x1154
#define ECONET_FE_TRTCM_CFG2      0x1014
#define ECONET_FE_TRTCM_CFG3      0x1084
#define ECONET_FE_TRTCM_DONE      0x40000000

/* Flow-counter config registers (one per frame-engine instance). */
#define ECONET_FE_FLOWCNT_CFG_LAN 0x0804
#define ECONET_FE_FLOWCNT_CFG_MID 0x4804
#define ECONET_FE_FLOWCNT_CFG_WAN 0x6804
#define ECONET_FE_FLOWCNT_CFG_HI  0x8804

#define ECONET_MDIO_BUSY          0x80000000
#define ECONET_MDIO_OPCODE_MASK   0x000f0000
#define ECONET_MDIO_OPCODE_SHIFT  16
#define ECONET_MDIO_OP_WRITE      0x5
#define ECONET_MDIO_OP_READ       0x9
/* Clause-45 transactions: address phase then a data phase. */
#define ECONET_MDIO_OP_C45_ADDR   0x0
#define ECONET_MDIO_OP_C45_WRITE  0x4
#define ECONET_MDIO_OP_C45_READ   0x8
#define ECONET_MDIO_REG_SHIFT     25
#define ECONET_MDIO_PHY_SHIFT     20
#define ECONET_MDIO_DATA_MASK     0x0000ffff

/* MDIO register 31 latches the switch page, register 16 the high half. */
#define ECONET_SWITCH_REG_PAGE    31
#define ECONET_SWITCH_REG_HIGH    16

/*
 * SoC switch register block (MediaTek MT7530-compatible layout).
 *
 * The vendor driver reaches these 32-bit registers either directly in the
 * frame-engine window (internal switch, addresses 0x8090/0x2004/...) or
 * through the p-bus window (external switch, addresses 0x0090/0x2004/...),
 * which is why the same register is 0x8000 bytes lower on the p-bus.  Both
 * windows decode into the same register image (RTL8370MState), so a register
 * written through one of them reads back through the other and the model
 * never keeps two copies of the switch state.
 *
 * Per-port registers live at 0x2000 + port * 0x100:
 *   +0x04  port mode in bits[1:0], pcr egress tag mode in bits[29:28]
 *   +0x10  port attribute in bits[7:6], pvc egress tag mode in bits[10:8]
 *   +0x14  PVID in bits[11:0]
 * The VLAN table is programmed through the control register:
 *   write VTCR = 0x80000000 | vid            read entry into VAWD1/VAWD2
 *   write VTCR = 0x80000000 | 0x1000 | vid   commit VAWD1/VAWD2 as entry
 *   read  VTCR until bit 31 clears           command completed
 * VAWD1 bit 30 marks a valid entry, VAWD2 holds two bits per port: 0 means
 * "not a member", 1 "untagged member", 2 "tagged member".
 */

/*
 * Two port numbering spaces are in play and must not be mixed:
 *
 *   ECONET_SW_*     the switch chip's own port indices, as they appear in the
 *                   switch register block, the VLAN table and the RX special
 *                   tag.  The chip numbers its front-panel ports from 0, so
 *                   panel port p (1..8, chassis order) is chip port p - 1:
 *                   chip 0..3 are the 1G ports (GE PHYs) and 4..7 the 2.5G
 *                   ports (RTL8221B PHYs).  Chip port 8 is the CPU port.
 *   ECONET_CORE_*   the shared switch_core forwarding device, where port 0 is
 *                   the CPU port and ports 1..8 are the front-panel ports, so
 *                   a core port number equals the panel port number.
 *
 * econet_sw_to_core_port() is the only place that translates between the two
 * spaces.  The RX special tag carries the register-side switch port as the
 * driver numbers it (1..4 for the 1G ports on this board, from lan_port_map[]),
 * which is also the panel and core port number; the three-bit field cannot
 * express a port number of 8.
 */
#define ECONET_PANEL_PORTS        8
#define ECONET_SW_PORT_NUM        9      /* chip port index space, 0..8 */
#define ECONET_SW_CPU_PORT        8
#define ECONET_SW_VLAN_NUM        4096

#define ECONET_CORE_NUM_PORTS     9
#define ECONET_CORE_CPU_PORT      0

/* Panel port p (1..8) <-> chip port. */
#define ECONET_SW_TO_PANEL(sw)    ((sw) + 1)

/* Chip/core port translation; returns -1 if the chip port is not wired. */
int econet_sw_to_core_port(unsigned sw);

#define ECONET_SW_PORT_BASE(p)    (0x2000 + (p) * 0x100)
#define ECONET_SW_PORT_MODE(p)    (ECONET_SW_PORT_BASE(p) + 0x04)
#define ECONET_SW_PORT_ATTR(p)    (ECONET_SW_PORT_BASE(p) + 0x10)
#define ECONET_SW_PORT_PVID(p)    (ECONET_SW_PORT_BASE(p) + 0x14)

/* Port MAC status (PMSR): bit 0 reports link, the rest is derived silicon
 * state the model keeps at zero. */
#define ECONET_SW_PMSR_BASE(p)    (0x3000 + (p) * 0x100)
#define ECONET_SW_PMSR_LINK       0x0001

/*
 * Per-port MIB counter group in the GDM window, read as 32-bit values
 * through the p-bus.  The vendor driver reads the packet counter at +0x68
 * and the byte counter at +0x70 of each 0x100-byte port group.
 */
#define ECONET_SW_MIB_GROUP(p)    (0x4000 + (p) * 0x100)
#define ECONET_SW_MIB_PKT         0x68
#define ECONET_SW_MIB_BYTES       0x70
#define ECONET_SW_MIB_PORTS       7

/* MIB control (frame-engine offset 0xcfe0): bit 31 enables counting and
 * bits [16+port] clear the counter of that port. */
#define ECONET_SW_MIB_CTRL        0xcfe0
#define ECONET_SW_MIB_EN          0x80000000

/* Decoded fields of the per-port registers (see the layout above). */
#define ECONET_SW_PORT_MODE_MASK      0x3    /* port mode, 0 = mac disabled */
#define ECONET_SW_PORT_PVC_ETAG_MASK  0x7    /* pvc egress tag mode */
#define ECONET_SW_PORT_PVC_ETAG_SHIFT 8
#define ECONET_SW_PORT_PVC_ETAG_TAGGED 1     /* keep/insert the 802.1Q tag */

#define ECONET_SW_VTCR            0x0090   /* p-bus address; FE offset 0x8090 */
#define ECONET_SW_VAWD1           0x0094
#define ECONET_SW_VAWD2           0x0098
#define ECONET_SW_VTCR_BUSY       0x80000000
#define ECONET_SW_VTCR_WRITE      0x00001000
#define ECONET_SW_VAWD1_VALID     0x40000000

/* Map a frame-engine offset onto the p-bus address of the same register. */
#define ECONET_SW_PBUS_ADDR(off)  ((off) & 0x7fff)

/*
 * The internal switch register block covers frame-engine offsets
 * 0x8000..0xbfff, i.e. p-bus addresses 0x0000..0x3fff (the size of the
 * register image).  The frame engine's own registers above that range (MDIO
 * at 0xf01c, the GDM block at 0xf8xx) are not switch registers.
 */
#define ECONET_SW_FE_WINDOW(off)  ((off) >= 0x8000 && (off) < 0xc000)

/*
 * PPE (packet processing engine) flow table.
 *
 * The driver programs one 64-byte flow-offload entry (FOE) at a time through
 * a staging window: it fills FE+0xf20 .. FE+0xf5c with the entry words and
 * then writes the command register FE+0xf1c:
 *
 *   ((index & 0xffff) << 8) | 1   load  the entry into the staging window
 *   ((index & 0xffff) << 8) | 3   store the staging window as the entry
 *   ((index & 0xffff) << 8) | 7   store a dual (multicast) entry
 *
 * Reading the command register returns bit 31 set once the transfer has
 * completed; the driver polls it at most ten times.
 *
 * Entry layout (little endian words):
 *   0x00  IB1: [29:28] state (2 = bound), [27:25] type (1 = IPv4 HNAPT),
 *              [24] ttl flag, [23:8] packet counter, [7:0] timestamp
 *   0x04  original source address          0x08  original destination address
 *   0x0c  original source port             0x0e  original destination port
 *   0x10  IB2: [8:5] destination port, [23:13] accounting group
 *   0x14  translated source address        0x18  translated destination address
 *   0x1c  translated source port           0x1e  translated destination port
 *   0x2c  ingress VLAN tag                 0x2e  special tag
 *   0x30  destination MAC                  0x38  source MAC
 */
#define ECONET_PPE_ENTRY_SIZE     64
/* PPE SRAM holds 512 entries; the 16K DRAM table is addressed by the driver
 * directly and never goes through the staging window. */
#define ECONET_PPE_ENTRIES        512
#define ECONET_PPE_WORDS          (ECONET_PPE_ENTRY_SIZE / 4)

#define ECONET_FE_PPE_FLOW_CFG    0x0e04
#define ECONET_FE_PPE_TB_CFG      0x0e1c
#define ECONET_FE_PPE_TB_BASE     0x0e20
/* The PPE command word doubles as the SRAM control register (0xf1c). */
#define ECONET_FE_PPE_CMD         ECONET_FE_PPE_SRAM_CTRL
#define ECONET_FE_PPE_DATA        0x0f20

/*
 * The 512-entry SRAM table is only a cache in front of a 16K-entry table in
 * guest memory, which the hardware locates with its internal hash.  The
 * model cannot use that hash, so it indexes the table the driver wrote
 * instead: a rate-limited scan collects the bound entries and lookups walk
 * that index.  This is functionally equivalent and costs one 1 MiB scan per
 * refresh interval at most.
 */
#define ECONET_PPE_DRAM_ENTRIES    0x4000
#define ECONET_PPE_DRAM_INDEX_MAX  256
#define ECONET_PPE_DRAM_REFRESH_NS (100 * 1000 * 1000)

#define ECONET_PPE_FLOW_FOE_EN    0x00010000   /* PPE_FLOW_CFG bit 16 */
#define ECONET_PPE_TB_CFG_DRAM    0x40000000   /* PPE_TB_CFG bit 30 */

#define ECONET_PPE_IB1            0x00
#define ECONET_PPE_IP_SRC         0x04
#define ECONET_PPE_IP_DST         0x08
#define ECONET_PPE_SPORT          0x0c
#define ECONET_PPE_DPORT          0x0e
#define ECONET_PPE_IB2            0x10
#define ECONET_PPE_NAT_SRC        0x14
#define ECONET_PPE_NAT_DST        0x18
#define ECONET_PPE_NAT_SPORT      0x1c
#define ECONET_PPE_NAT_DPORT      0x1e
#define ECONET_PPE_DMAC           0x30
#define ECONET_PPE_SMAC           0x38

#define ECONET_PPE_IB1_STATE_MASK 0x30000000
#define ECONET_PPE_IB1_BOUND      0x20000000
#define ECONET_PPE_IB1_TYPE_MASK  0x0e000000
#define ECONET_PPE_IB1_TYPE_SHIFT 25
#define ECONET_PPE_IB1_TYPE_IPV4  1
#define ECONET_PPE_IB1_PKTS_MASK  0x00ffff00
#define ECONET_PPE_IB2_DP_MASK    0x000001e0
#define ECONET_PPE_IB2_DP_SHIFT   5

/* Realtek PHY indirect (MMD) window: register 13 selects the device,
 * register 14 carries the address/data and a write of 0x4000 | device to
 * register 13 executes the transaction. */
#define ECONET_PHY_REG_MMD_ADDR   13
#define ECONET_PHY_REG_MMD_DATA   14
#define ECONET_PHY_REG_PAGE       31
#define ECONET_PHY_MMD_EXEC       0x4000

#define ECONET_SWITCH_PHY_NUM     32
#define ECONET_PHY_REG_COUNT      32
/* Small associative store for the MMD space, keyed by (device, address). */
#define ECONET_PHY_MMD_ENTRIES    128

typedef struct EconetPhyMmd {
    uint32_t tag;              /* device << 16 | address, UINT32_MAX if free */
    uint16_t value;
} EconetPhyMmd;

typedef struct EconetPhyState {
    /* Clause-22 register file, write-after-read consistent. */
    uint16_t regs[ECONET_PHY_REG_COUNT];
    /* Page selected through register 31. */
    uint16_t page;
    /* Realtek MMD indirect window state. */
    uint16_t mmd_dev;
    uint16_t mmd_addr;
    bool mmd_armed;
    EconetPhyMmd mmd[ECONET_PHY_MMD_ENTRIES];
    uint32_t mmd_next;
    /* One-shot 0xb800 completion bit armed by a 0xb820 write. */
    bool b800_arm;
    /* Analog comparator result used by the SerDes/Rext calibration loops. */
    bool cmp_bit;
} EconetPhyState;

#define TYPE_ECONET_SWITCH "econet-switch"
OBJECT_DECLARE_SIMPLE_TYPE(EconetSwitchState, ECONET_SWITCH)

/*
 * Frame-engine QDMA (LAN instance).  The register block starts at
 * FE + 0x4000; TX rings use 0x100+0x20*ring, RX rings 0x200+0x20*ring.
 * Descriptors are 32 bytes; word3 carries the address of the next
 * descriptor, but the model walks the rings linearly from its DMA index,
 * because the indices the driver kicks are the low 12 bits of the
 * descriptor physical address (rings live in one 4 KiB page).
 */
#define ECONET_FE_QDMA_OFFSET    0x4000
#define ECONET_FE_QDMA_SIZE      0x4000
/* Base of the WAN frame-engine instance; the LAN one is at offset 0. */
#define ECONET_FE_WAN_OFFSET     0x6000
#define ECONET_QDMA_TX_RINGS     8
#define ECONET_QDMA_RX_RINGS     16
#define ECONET_QDMA_DESC_SIZE    32
#define ECONET_QDMA_DESC_LIMIT   128
#define ECONET_QDMA_TX_BASE(q)   (0x100 + 0x20 * (q))
#define ECONET_QDMA_RX_BASE(q)   (0x200 + 0x20 * (q))
#define ECONET_QDMA_TX_IDX(q)    (0x108 + 0x20 * (q))
#define ECONET_QDMA_TX_DMAIDX(q) (0x10c + 0x20 * (q))
#define ECONET_QDMA_RX_CNT(q)    (0x204 + 0x20 * (q))
#define ECONET_QDMA_RX_IDX(q)    (0x208 + 0x20 * (q))
#define ECONET_QDMA_RX_DMAIDX(q) (0x20c + 0x20 * (q))
#define ECONET_QDMA_STATUS_TX    0x020
#define ECONET_QDMA_STATUS_RX    0x024
/*
 * TX completion: the driver always reads the single word at Q+0x5c, takes the
 * ring from the used-pool entry and walks at most count entries starting at
 * first, so both fields are fixed by the hardware layout.
 */
#define ECONET_QDMA_TX_DONE      0x05c
#define ECONET_QDMA_USED_POOL    0x050
/* The driver indexes the completion table with a ten-bit mask. */
#define QDMA_USED_POOL_MASK      0x3ff
/* Q+0x54: completion table size, stored but not used by the model. */
#define ECONET_QDMA_USED_LEN     0x054

/* Descriptor word 1 flags. */
#define ECONET_QDMA_DDONE        (1u << 31)
/*
 * RX word1 bit 30 is set by the hardware when the received frame did not
 * fit into the posted buffer.  qdma_bm_receive_packets() drops the frame
 * and complains about a packet size overflow when it sees the bit, so a
 * successful delivery must leave it clear.  The driver does not consume
 * any start/end-of-frame flags.
 */
#define ECONET_QDMA_RX_OVERFLOW  (1u << 30)
#define ECONET_QDMA_LEN_MASK     0xffff

typedef struct EconetQdmaRing {
    uint32_t base;              /* ring base address (guest physical) */
    uint32_t cursor;            /* last 12-bit producer index programmed */
    uint32_t didx;              /* hardware consumer index */
    uint32_t count;             /* ring length, 0 until calibrated */
} EconetQdmaRing;

typedef struct EconetQdmaState {
    EconetQdmaRing tx[ECONET_QDMA_TX_RINGS];
    EconetQdmaRing rx[ECONET_QDMA_RX_RINGS];
    uint32_t status_tx;         /* Q+0x20, write-1-to-clear, one bit/ring */
    uint32_t status_rx;         /* Q+0x24, write-1-to-clear, one bit/ring */
    uint32_t used_pool;         /* Q+0x50, TX completion table pointer */
    uint32_t used_len;          /* Q+0x54, completion table size (unused) */
} EconetQdmaState;

struct EconetSwitchState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;

    /* Frame-engine register window below 0x8000; the switch block at
     * 0x8000 and above lives in the chip image. */
    uint32_t regs[ECONET_SWITCH_MMIO_SIZE / sizeof(uint32_t)];

    /* Shared switch register image (rtl8370m framework). */
    RTL8370MState chip;

    /* VLAN/port forwarding data plane shared with the other switch models. */
    SwitchCore core;

    /* P-bus indirect-access state. */
    uint32_t pbus_page;
    uint32_t pbus_latch;

    /*
     * Decoded SoC switch VLAN configuration.  The driver programs the VLAN
     * table through the VTCR/VAWD interface, so the model keeps the decoded
     * table here and mirrors it into the shared switch forwarding core.
     */
    uint32_t vlan_wadv1[ECONET_SW_VLAN_NUM];     /* entry attributes */
    uint32_t vlan_port_code[ECONET_SW_VLAN_NUM]; /* two bits per port */
    uint16_t vlan_pvid[ECONET_SW_PORT_NUM];      /* per-port PVID */
    uint32_t vlan_stage1;                        /* VAWD1 staging register */
    uint32_t vlan_stage2;                        /* VAWD2 staging register */

    /*
     * Per-port configuration decoded from the port mode (base + 0x04) and
     * port attribute (base + 0x10) registers, indexed by chip port.  Ports
     * start enabled, so a port mode field the driver never programmed keeps
     * the port up.
     */
    bool port_enabled[ECONET_SW_PORT_NUM];
    bool port_egress_tagged[ECONET_SW_PORT_NUM];

    /* Last port matrix written to the port mode register, per chip port. */
    uint8_t port_matrix[ECONET_SW_PORT_NUM];

    /* PPE flow table as programmed through the staging window. */
    uint8_t ppe_foe[ECONET_PPE_ENTRIES][ECONET_PPE_ENTRY_SIZE];
    uint8_t ppe_bound[ECONET_PPE_ENTRIES / 8];   /* bound-entry bitmap */
    uint16_t ppe_dram_index[ECONET_PPE_DRAM_INDEX_MAX];
    unsigned ppe_dram_index_num;
    int64_t ppe_dram_refresh_ns;
    uint64_t ppe_hits;                           /* offloaded frames */

    /* Latched Clause-45 address phase (device, PHY and register). */
    uint32_t c45_dev;
    uint32_t c45_phy;
    uint32_t c45_addr;
    bool c45_valid;                              /* address phase pending */

    /* Internal PHY MMD window, driven through the MDIO address 0 path. */
    int intr_mmd_state;
    uint16_t intr_mmd_dev;
    uint16_t intr_mmd_addr;

    /* Frame-engine QDMA data path and its four interrupt groups. */
    EconetQdmaState qdma;
    qemu_irq irq[4];

    /* External PHY register files, indexed by MDIO address. */
    EconetPhyState phy[ECONET_SWITCH_PHY_NUM];
};

/*
 * Deliver a frame that the CPU port (frame-engine GMAC) transmitted to the
 * switch ports selected by its VLAN.  Called from the frame-engine data path.
 */
void econet_switch_cpu_transmit(EconetSwitchState *s, const uint8_t *buf,
                                size_t len);

/* Frame-engine QDMA register window and receive injection. */
bool econet_fe_is_qdma_offset(hwaddr offset);
uint64_t econet_fe_read(EconetSwitchState *s, hwaddr offset);
void econet_fe_write(EconetSwitchState *s, hwaddr offset, uint64_t value);
void econet_fe_receive(EconetSwitchState *s, uint8_t src_port,
                       const uint8_t *buf, size_t len);
void econet_fe_reset(EconetSwitchState *s);
/* Recompute the QDMA interrupt lines from the migrated ring state. */
void econet_fe_post_load(EconetSwitchState *s);

/* PPE flow-table window and hardware offload lookup. */
void econet_fe_ppe_cmd(EconetSwitchState *s, uint32_t value);
bool econet_fe_ppe_offload(EconetSwitchState *s, const uint8_t *buf,
                           size_t len);

#endif /* HW_NET_ECONET_SWITCH_H */
