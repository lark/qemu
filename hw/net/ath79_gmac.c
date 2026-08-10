/*
 * Atheros QCA956x GMAC Ethernet Controller Emulation
 *
 * Implements:
 *  - the MDIO (MII Management) interface used by the kernel's ag71xx driver
 *    to drive the integrated TP9343/S17 switch, and
 *  - the ag71xx DMA descriptor ring for the real data path (eth0).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "exec/cpu-common.h"
#include "system/physmem.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/net/ath79_gmac.h"
#include "hw/net/switch_core.h"
#include "migration/vmstate.h"

/* ag71xx descriptor layout (in guest RAM) */
typedef struct AG71xxDesc {
    uint32_t data;   /* buffer physical address */
    uint32_t ctrl;   /* DESC_EMPTY/DESC_MORE + length (bits 0..11) */
    uint32_t next;   /* next descriptor address */
    uint32_t pad;
} AG71xxDesc;

#define ATH79_MAX_FRAME  2048
/* The ag71xx driver subtracts ETH_FCS_LEN from the RX descriptor length
 * (ag71xx_main.c: ag71xx_rx_packets: pktlen -= ETH_FCS_LEN).  The hardware
 * reports the received frame length *including* the 4-byte FCS, so the
 * emulated GMAC must store size + FCS_LEN in the descriptor length field. */
#define ATH79_FCS_LEN    4

/*
 * The guest is a big-endian MIPS system; the ag71xx descriptor ring lives
 * in guest RAM with each 32-bit field stored big-endian.  cpu_physical_
 * memory_read/write use host (little-endian) byte order, so swap the
 * descriptor words on the way in/out.
 */
static void ath79_gmac_ld_desc(hwaddr pos, AG71xxDesc *d)
{
    physical_memory_read(pos, d, sizeof(*d));
    d->data = bswap32(d->data);
    d->ctrl = bswap32(d->ctrl);
    d->next = bswap32(d->next);
}

static void ath79_gmac_st_desc(hwaddr pos, const AG71xxDesc *d)
{
    AG71xxDesc t = *d;
    t.data = bswap32(t.data);
    t.ctrl = bswap32(t.ctrl);
    t.next = bswap32(t.next);
    physical_memory_write(pos, &t, sizeof(t));
}

/* -----------------------------------------------------------------
 * Interrupt update
 * ----------------------------------------------------------------- */
static void ath79_gmac_update_irq(ATH79GMACState *s)
{
    bool level = (s->int_status & s->int_enable) != 0;

    if (level) {
    } else {
    }
    qemu_set_irq(s->irq, level);
}

/* -----------------------------------------------------------------
 * MDIO transaction
 * ----------------------------------------------------------------- */
static void ath79_gmac_do_mdio(ATH79GMACState *s, bool is_read)
{
    uint32_t phy, reg;
    uint16_t val = 0;

    phy = (s->mii_addr >> 8) & 0x1f;
    reg = s->mii_addr & 0x1f;

    if (s->switch_dev) {
        if (is_read) {
            if (ath79_eth_mdio_read(s->switch_dev, phy, reg, &val) == 0) {
                s->mii_status = val;
            } else {
                s->mii_status = 0;
            }
        } else {
            ath79_eth_mdio_write(s->switch_dev, phy, reg,
                                 s->mii_ctrl & 0xffff);
        }
    } else {
        s->mii_status = 0;
    }

    /* Transaction completes immediately in emulation. */
    s->mii_cmd = ATH79_MII_CMD_WRITE;
}

/* -----------------------------------------------------------------
 * DMA TX
 * ----------------------------------------------------------------- */
static void ath79_gmac_tx_start(ATH79GMACState *s)
{
    AG71xxDesc desc;
    uint8_t buf[ATH79_MAX_FRAME];
    uint32_t pos = s->tx_pos;
    unsigned int guard = 0;
    unsigned int frame_len = 0;

    if (!s->tx_pos_valid || !s->switch_dev) {
        return;
    }

    while (guard++ < 512) {
        uint32_t len;
        bool more;

        ath79_gmac_ld_desc(pos, &desc);
        if (desc.ctrl & ATH79_DESC_EMPTY) {
            break;          /* no (more) pending frame */
        }

        len = desc.ctrl & ATH79_DESC_PKTLEN_M;
        if (len > ATH79_MAX_FRAME) {
            len = ATH79_MAX_FRAME;
        }
        more = !!(desc.ctrl & ATH79_DESC_MORE);

        if (len > 0 && frame_len + len <= ATH79_MAX_FRAME) {
            physical_memory_read(desc.data, buf + frame_len, len);
            frame_len += len;
        }

        /* Mark the descriptor empty so the driver can reclaim it. */
        desc.ctrl |= ATH79_DESC_EMPTY;
        ath79_gmac_st_desc(pos, &desc);

        pos = desc.next;
        s->tx_pos = pos;

        /* A non-MORE descriptor ends the frame: forward it now. */
        if (!more && frame_len > 0) {
            switch_core_forward(&s->switch_dev->core, s->cpu_port_id,
                                buf, frame_len);
            frame_len = 0;
        }

        s->tx_status |= ATH79_TX_STATUS_PS;
        s->int_status |= ATH79_INT_TX_PS;
        ath79_gmac_update_irq(s);

        if (pos == 0) {
            break;
        }
    }
}

/* -----------------------------------------------------------------
 * DMA RX entry point (called by the switch CPU port)
 * ----------------------------------------------------------------- */
void ath79_gmac_cpu_receive(ATH79GMACState *s, const uint8_t *buf, size_t size)
{
    AG71xxDesc desc;
    uint32_t pos;
    bool rx_en = (s->mac_cfg1 & ATH79_MAC_CFG1_RXE) &&
                 (s->rx_ctrl & ATH79_RX_CTRL_RXE);

    if (size > ATH79_MAX_FRAME) {
        size = ATH79_MAX_FRAME;
    }
    if (!rx_en || !s->rx_pos_valid || size == 0) {
        return;
    }

    pos = s->rx_pos;
    ath79_gmac_ld_desc(pos, &desc);
    if (!(desc.ctrl & ATH79_DESC_EMPTY)) {
        /* No free descriptor: signal RX overflow so the driver's NAPI
         * poll notices RX_STATUS_OF and restarts the RX engine. */
        s->rx_status |= ATH79_RX_STATUS_OF;
        s->int_status |= ATH79_INT_RX_OF;
        ath79_gmac_update_irq(s);
        return;
    }

    physical_memory_write(desc.data, buf, size);

    /* Clear DESC_EMPTY and store the frame length (incl. FCS, as the
     * ag71xx driver expects it to subtract ETH_FCS_LEN). */
    desc.ctrl = (desc.ctrl & ~ATH79_DESC_EMPTY) & ~(ATH79_DESC_PKTLEN_M);
    desc.ctrl |= (size + ATH79_FCS_LEN) & ATH79_DESC_PKTLEN_M;
    ath79_gmac_st_desc(pos, &desc);

    s->rx_pos = desc.next;

    s->rx_status |= ATH79_RX_STATUS_PR;
    s->int_status |= ATH79_INT_RX_PR;
    ath79_gmac_update_irq(s);
}

/* -----------------------------------------------------------------
 * MMIO register access
 * ----------------------------------------------------------------- */
static uint64_t ath79_gmac_read(void *opaque, hwaddr addr, unsigned size)
{
    ATH79GMACState *s = ATH79_GMAC(opaque);

    switch (addr) {
    case ATH79_GMAC_MAC_CFG1:
        return s->mac_cfg1;
    case ATH79_GMAC_MAC_CFG2:
        return s->mac_cfg2;
    case ATH79_GMAC_MAC_MFL:
        return s->mac_mfl;
    case ATH79_GMAC_MAC_IFCTL:
        return s->mac_ifctl;
    case ATH79_GMAC_MII_CFG:
        return s->mii_cfg;
    case ATH79_GMAC_MII_CMD:
        return s->mii_cmd;
    case ATH79_GMAC_MII_ADDR:
        return s->mii_addr;
    case ATH79_GMAC_MII_CTRL:
        return s->mii_ctrl;
    case ATH79_GMAC_MII_STATUS:
        return s->mii_status;
    case ATH79_GMAC_MII_IND:
        /* Not busy once the transaction has completed. */
        return 0;
    case ATH79_GMAC_MAC_ADDR1:
        return s->mac_addr1;
    case ATH79_GMAC_MAC_ADDR2:
        return s->mac_addr2;
    case ATH79_GMAC_FIFO_CFG0:
    case ATH79_GMAC_FIFO_CFG1:
    case ATH79_GMAC_FIFO_CFG2:
    case ATH79_GMAC_FIFO_CFG3:
    case ATH79_GMAC_FIFO_CFG4:
    case ATH79_GMAC_FIFO_CFG5:
        return s->fifo_cfg[(addr - ATH79_GMAC_FIFO_CFG0) / 4];
    case ATH79_GMAC_TX_CTRL:
        return s->tx_ctrl;
    case ATH79_GMAC_TX_DESC:
        return s->tx_desc;
    case ATH79_GMAC_TX_STATUS:
        return s->tx_status;
    case ATH79_GMAC_RX_CTRL:
        return s->rx_ctrl;
    case ATH79_GMAC_RX_DESC:
        return s->rx_desc;
    case ATH79_GMAC_RX_STATUS:
        return s->rx_status;
    /* DMA state-machine / FIFO-depth registers.  ag71xx_check_dma_stuck()
     * treats an all-zero RX_SM/TX_SM/FIFO_DEPTH as a stuck DMA and schedules
     * a hw reset; return a non-zero FIFO depth so the TX-completion probe
     * never mis-detects a hang and spins on restart_work. */
    case ATH79_GMAC_TX_SM:
        return 0x00000000;
    case ATH79_GMAC_RX_SM:
        return 0x00000000;
    case ATH79_GMAC_FIFO_DEPTH:
        return 0x00000001;
    case ATH79_GMAC_INT_ENABLE:
        return s->int_enable;
    case ATH79_GMAC_INT_STATUS:
        /* ag71xx INT_STATUS is read-to-clear: the ISR reads the pending
         * bits but never writes the register back (see ag71xx_interrupt),
         * so the hardware must latch-and-clear the status on a read.
         * Without this the IRQ line stays asserted after NAPI re-enables
         * INT_POLL, producing an interrupt storm and 100% guest CPU. */
        {
            uint32_t st = s->int_status;
            s->int_status = 0;
            ath79_gmac_update_irq(s);
            return st;
        }
    default:
        return 0;
    }
}

static void ath79_gmac_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    ATH79GMACState *s = ATH79_GMAC(opaque);

    switch (addr) {
    case ATH79_GMAC_MAC_CFG1:
        if (val & ATH79_MAC_CFG1_SR) {
            /* Soft reset: reinitialise the DMA/state machine.  The ag71xx
             * driver writes MAC_CFG1_SR at the top of ag71xx_hw_init(); if the
             * model does not clear the DMA state here, a stale RX/TX position or a
             * latched interrupt from a previous open can poison the next one. */
            s->tx_ctrl = 0;  s->rx_ctrl = 0;
            s->tx_status = 0; s->rx_status = 0;
            s->int_status = 0;
            s->tx_pos = 0; s->rx_pos = 0;
            s->tx_pos_valid = false; s->rx_pos_valid = false;
            qemu_set_irq(s->irq, 0);
        }
        /* SR is self-clearing on hardware. */
        s->mac_cfg1 = (uint32_t)val & ~ATH79_MAC_CFG1_SR;
        break;
    case ATH79_GMAC_MAC_CFG2:
        s->mac_cfg2 = val;
        break;
    case ATH79_GMAC_MAC_MFL:
        s->mac_mfl = val;
        break;
    case ATH79_GMAC_MAC_IFCTL:
        s->mac_ifctl = val;
        break;
    case ATH79_GMAC_FIFO_CFG0:
    case ATH79_GMAC_FIFO_CFG1:
    case ATH79_GMAC_FIFO_CFG2:
    case ATH79_GMAC_FIFO_CFG3:
    case ATH79_GMAC_FIFO_CFG4:
    case ATH79_GMAC_FIFO_CFG5:
        s->fifo_cfg[(addr - ATH79_GMAC_FIFO_CFG0) / 4] = val;
        break;
    case ATH79_GMAC_MII_CFG:
        s->mii_cfg = val;
        break;
    case ATH79_GMAC_MII_ADDR:
        s->mii_addr = val;
        break;
    case ATH79_GMAC_MII_CTRL:
        s->mii_ctrl = val;
        /* A write to MII_CTRL triggers the MDIO write transaction.
         * ag71xx_mdio_mii_write() never writes MII_CMD for a write, so
         * without this the switch would never receive any register writes. */
        if (s->switch_dev) {
            ath79_gmac_do_mdio(s, false);
        }
        break;
    case ATH79_GMAC_MII_CMD:
        s->mii_cmd = val;
        /* Only a read command (MII_CMD_READ) starts an MDIO transaction;
         * writing MII_CMD_WRITE merely resets the state machine. */
        if (val & ATH79_MII_CMD_READ) {
            ath79_gmac_do_mdio(s, true);
        }
        break;
    case ATH79_GMAC_MAC_ADDR1:
        s->mac_addr1 = val;
        break;
    case ATH79_GMAC_MAC_ADDR2:
        s->mac_addr2 = val;
        break;
    case ATH79_GMAC_TX_CTRL:
        s->tx_ctrl = val;
        if ((val & ATH79_TX_CTRL_TXE) && (s->mac_cfg1 & ATH79_MAC_CFG1_TXE)) {
            ath79_gmac_tx_start(s);
        }
        break;
    case ATH79_GMAC_TX_DESC:
        s->tx_desc = val;
        s->tx_pos = val;
        s->tx_pos_valid = (val != 0);
        break;
    case ATH79_GMAC_TX_STATUS:
        s->tx_status &= ~val;
        break;
    case ATH79_GMAC_RX_CTRL:
        s->rx_ctrl = val;
        break;
    case ATH79_GMAC_RX_DESC:
        s->rx_desc = val;
        s->rx_pos = val;
        s->rx_pos_valid = (val != 0);
        break;
    case ATH79_GMAC_RX_STATUS:
        s->rx_status &= ~val;
        break;
    case ATH79_GMAC_INT_ENABLE:
        s->int_enable = val;
        ath79_gmac_update_irq(s);
        break;
    case ATH79_GMAC_INT_STATUS:
        /* Write-1-to-clear (ag71xx writes the read value back). */
        s->int_status &= ~val;
        ath79_gmac_update_irq(s);
        break;
    default:
        /* Accept writes to other registers silently (U-Boot compatibility). */
        break;
    }
}

static const MemoryRegionOps ath79_gmac_ops = {
    .read  = ath79_gmac_read,
    .write = ath79_gmac_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void ath79_gmac_reset(Object *obj, ResetType type)
{
    ATH79GMACState *s = ATH79_GMAC(obj);

    s->mii_cfg = 0;
    s->mii_cmd = 0;
    s->mii_addr = 0;
    s->mii_ctrl = 0;
    s->mii_status = 0;
    s->mac_cfg1 = 0;
    s->mac_cfg2 = 0;
    s->mac_mfl = 0;
    s->mac_ifctl = 0;
    s->mac_addr1 = 0;
    s->mac_addr2 = 0;
    memset(s->fifo_cfg, 0, sizeof(s->fifo_cfg));
    s->tx_ctrl = 0;
    s->rx_ctrl = 0;
    s->tx_status = 0;
    s->rx_status = 0;
    s->int_enable = 0;
    s->int_status = 0;
    s->tx_pos = 0;
    s->rx_pos = 0;
    s->tx_pos_valid = false;
    s->rx_pos_valid = false;

    qemu_set_irq(s->irq, 0);
}

static void ath79_gmac_realize(DeviceState *dev, Error **errp)
{
    ATH79GMACState *s = ATH79_GMAC(dev);

    memory_region_init_io(&s->mmio, OBJECT(s), &ath79_gmac_ops, s,
                          TYPE_ATH79_GMAC, ATH79_GMAC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static void ath79_gmac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = ath79_gmac_realize;
    rc->phases.enter = ath79_gmac_reset;
}

static const TypeInfo ath79_gmac_info = {
    .name          = TYPE_ATH79_GMAC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ATH79GMACState),
    .class_init    = ath79_gmac_class_init,
};

static void ath79_gmac_register_types(void)
{
    type_register_static(&ath79_gmac_info);
}

type_init(ath79_gmac_register_types)
