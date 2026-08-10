/*
 * Atheros QCA956x GMAC Ethernet Controller Emulation
 *
 * Implements the MDIO (MII Management) interface used by the kernel's
 * ag71xx driver to drive the integrated TP9343/S17 switch, plus the
 * ag71xx DMA descriptor ring used for the real data path (eth0).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ATH79_GMAC_H
#define HW_ATH79_GMAC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "net/net.h"
#include "hw/net/ath79_eth.h"

#define ATH79_GMAC_MMIO_SIZE  0x1000

#define TYPE_ATH79_GMAC "ath79-gmac"
OBJECT_DECLARE_SIMPLE_TYPE(ATH79GMACState, ATH79_GMAC)

/* Register offsets (from ag71xx / U-Boot qca-eth-956x.h) */
#define ATH79_GMAC_MAC_CFG1        0x000
#define ATH79_GMAC_MAC_CFG2        0x004
#define ATH79_GMAC_MAC_MFL         0x010
#define ATH79_GMAC_MII_CFG         0x020
#define ATH79_GMAC_MII_CMD         0x024
#define ATH79_GMAC_MII_ADDR        0x028
#define ATH79_GMAC_MII_CTRL        0x02c
#define ATH79_GMAC_MII_STATUS      0x030
#define ATH79_GMAC_MII_IND         0x034
#define ATH79_GMAC_MAC_IFCTL       0x038
#define ATH79_GMAC_MAC_ADDR1       0x040
#define ATH79_GMAC_MAC_ADDR2       0x044
#define ATH79_GMAC_FIFO_CFG0       0x048
#define ATH79_GMAC_FIFO_CFG1       0x04c
#define ATH79_GMAC_FIFO_CFG2       0x050
#define ATH79_GMAC_FIFO_CFG3       0x054
#define ATH79_GMAC_FIFO_CFG4       0x058
#define ATH79_GMAC_FIFO_CFG5       0x05c
#define ATH79_GMAC_TX_CTRL         0x180
#define ATH79_GMAC_TX_DESC         0x184
#define ATH79_GMAC_TX_STATUS       0x188
#define ATH79_GMAC_RX_CTRL         0x18c
#define ATH79_GMAC_RX_DESC         0x190
#define ATH79_GMAC_RX_STATUS       0x194
#define ATH79_GMAC_INT_ENABLE      0x198
#define ATH79_GMAC_INT_STATUS      0x19c
#define ATH79_GMAC_FIFO_DEPTH      0x1a8
#define ATH79_GMAC_RX_SM           0x1b0
#define ATH79_GMAC_TX_SM           0x1b4

/* MII command / indicator bits */
#define ATH79_MII_CMD_READ         0x1
#define ATH79_MII_CMD_WRITE        0x0

/* MAC_CFG1 bits (ag71xx hw init sequence) */
#define ATH79_MAC_CFG1_TXE         BIT(0)   /* Tx enable */
#define ATH79_MAC_CFG1_RXE         BIT(2)   /* Rx enable */
#define ATH79_MAC_CFG1_SR          BIT(31)  /* Soft reset (self-clearing) */

/* ag71xx descriptor flags */
#define ATH79_DESC_EMPTY           BIT(31)
#define ATH79_DESC_MORE            BIT(24)
/* QCA956x reports a 14-bit packet length (ag71xx: desc_pktlen_mask = SZ_16K-1) */
#define ATH79_DESC_PKTLEN_M        0x3fff

/* DMA control bits */
#define ATH79_TX_CTRL_TXE          BIT(0)
#define ATH79_RX_CTRL_RXE          BIT(0)
#define ATH79_TX_STATUS_PS         BIT(0)
#define ATH79_RX_STATUS_PR         BIT(0)
#define ATH79_RX_STATUS_OF         BIT(2)   /* RX ring overflow (ag71xx: RX_STATUS_OF) */
#define ATH79_INT_RX_PR            BIT(4)
#define ATH79_INT_RX_OF            BIT(6)   /* ag71xx: AG71XX_INT_RX_OF */
#define ATH79_INT_TX_PS            BIT(0)

struct ATH79GMACState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq     irq;

    /* MDIO / MII management state */
    uint32_t mii_cfg;
    uint32_t mii_cmd;
    uint32_t mii_addr;    /* (PHY << 8) | REG */
    uint32_t mii_ctrl;    /* write data */
    uint32_t mii_status;  /* read data */

    /* MAC configuration */
    uint32_t mac_cfg1;
    uint32_t mac_cfg2;
    uint32_t mac_mfl;
    uint32_t mac_ifctl;
    uint32_t mac_addr1, mac_addr2;

    /* FIFO configuration (written by ag71xx_hw_setup / link_adjust) */
    uint32_t fifo_cfg[6];

    /* DMA state */
    uint32_t tx_ctrl, rx_ctrl;
    uint32_t tx_desc, rx_desc;    /* last written ring base */
    uint32_t tx_status, rx_status;
    uint32_t int_enable, int_status;
    uint32_t tx_pos, rx_pos;      /* next descriptor position to walk */
    bool     tx_pos_valid, rx_pos_valid;

    /* Connection to the integrated switch (CPU port). */
    ATH79EthState *switch_dev;
    uint8_t        cpu_port_id;   /* switch port connected to this GMAC */
    uint8_t        gmac_id;       /* 0 = eth0, 1 = eth1 */
};

/* Called by the switch to deliver a frame received from an external port
 * into this GMAC's RX DMA ring (the CPU-port receive path). */
void ath79_gmac_cpu_receive(ATH79GMACState *s, const uint8_t *buf,
                            size_t size);

#endif /* HW_ATH79_GMAC_H */
