/*
 * Realtek RTL8686 / RTL8198D GMAC Ethernet Controller Emulation
 *
 * Implements the RLE0787 register set used by the kernel's re8670 /
 * re8686_rtl9607c driver.  The GMAC acts as the CPU port of the
 * integrated RTL9607C switch:
 *   TX: the driver chains DMA descriptors (5 rings) in guest RAM; the
 *       model walks the ring on kick, reads opts2.tx_portmask, and forwards
 *       the frame to the switch core (CPU port).
 *   RX: the switch core delivers frames via cpu_rx; the model writes the
 *       frame into the RX descriptor ring, sets opts3.src_port_num from the
 *       source switch port, and raises ISR1.
 *
 * No NIC is created: the only connection to the outside is through the
 * switch core, mirroring the real SoC (GMAC0 ↔ switch CPU port).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "exec/cpu-common.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/net/rtl8686_gmac.h"
#include "hw/net/switch_core.h"
#include "migration/vmstate.h"

/* -----------------------------------------------------------------
 * Interrupt update
 *
 * The driver polls/clears ISR1 (0x0d8, read-to-clear) and the 16-bit
 * ISR (0x03e).  A single IRQ line is raised when any enabled pending bit
 * is set; gated by IMR1 for ISR1 bits.
 * ----------------------------------------------------------------- */
static void rtl8686_gmac_update_irq(RTL8686GMACState *s)
{
    bool level = (s->isr1 & s->imr1) != 0 ||
                 (s->isr & s->imr) != 0;

    qemu_set_irq(s->irq, level);
}

/* -----------------------------------------------------------------
 * Register helpers (flat little-endian array; guest MIPS is big-endian
 * so MMIO reads/writes are byte-swapped by the memory region).
 * ----------------------------------------------------------------- */
static uint32_t rtl8686_reg_get(RTL8686GMACState *s, hwaddr off)
{
    if (off + 4 > s->reg_size) {
        return 0;
    }
    return ldl_le_p(s->regs + off);
}

static void rtl8686_reg_set(RTL8686GMACState *s, hwaddr off, uint32_t val)
{
    if (off + 4 <= s->reg_size) {
        stl_le_p(s->regs + off, val);
    }
}

/* -----------------------------------------------------------------
 * DMA TX
 *
 * Called when the driver kicks the TX engine (write to IO_CMD with
 * TX_POLL).  The driver posts chained dma_tx_desc (20-byte) descriptors
 * in guest RAM; the ring is walked from the current position until a
 * slot without OWN is found.  Each descriptor's opts3[23:28]
 * (tx_portmask) selects the physical switch ports the frame goes to.
 * ----------------------------------------------------------------- */
static void rtl8686_gmac_tx_start(RTL8686GMACState *s)
{
    uint8_t ring;

    for (ring = 0; ring < RTL_GMAC_TX_RINGS; ring++) {
        uint32_t pos, base;
        unsigned int guard;

        if (!s->tx_ring_valid[ring] || !s->tx_ring_base[ring]) {
            continue;
        }
        base = s->tx_ring_base[ring] & ~0xa0000000u;   /* strip kseg1 mask */
        pos  = s->tx_ring_pos[ring] ? s->tx_ring_pos[ring] : base;
        guard = 0;

        while (guard++ < 256) {
            uint8_t buf[RTL_GMAC_MAX_FRAME];
            uint32_t opts1, opts2, opts3, addr;
            uint32_t len, tx_portmask;
            bool own, fs, ls, ring_end;
            size_t frame_len = 0;

            /* Descriptor is big-endian in guest RAM. */
            addr  = rtl8686_ld_be32(pos + offsetof(RTL8686TxDesc, addr));
            opts1 = rtl8686_ld_be32(pos + offsetof(RTL8686TxDesc, opts1));
            opts2 = rtl8686_ld_be32(pos + offsetof(RTL8686TxDesc, opts2));
            opts3 = rtl8686_ld_be32(pos + offsetof(RTL8686TxDesc, opts3));

            own = !!(opts1 & RTL_TX_DESC_OWN);
            if (!own) {
                break;   /* driver hasn't posted this descriptor */
            }
            fs = !!(opts1 & RTL_TX_DESC_FS);
            ls = !!(opts1 & RTL_TX_DESC_LS);
            ring_end = !!(opts1 & RTL_TX_DESC_RING_END);
            len = opts1 & RTL_TX_DESC_LEN_M;
            /* tx_portmask sits in opts3[23:28] (6 bits, see facts §9). */
            tx_portmask = (opts3 >> RTL_TX_OPTS3_PORTMASK_S) &
                          RTL_TX_OPTS3_PORTMASK_M;
            /* The kseg1 cache mask (0xa0000000) is set by the driver on
             * buffer addresses; strip it for the DMA access. */
            addr &= ~0xa0000000u;
            if (len > RTL_GMAC_MAX_FRAME) {
                len = RTL_GMAC_MAX_FRAME;
            }
            if (addr && len > 0) {
                physical_memory_read(addr, buf, len);
            }
            (void)opts2;   /* opts2 is the CVLAN fields, unused here */

            /* Clear OWN so the driver can reclaim the descriptor. */
            opts1 &= ~RTL_TX_DESC_OWN;
            rtl8686_st_be32(pos + offsetof(RTL8686TxDesc, opts1), opts1);

            /* Advance to the next descriptor (20 bytes); wrap at the ring
             * end marker (RingEnd, bit 30). */
            if (ring_end) {
                pos = base;
            } else {
                pos += sizeof(RTL8686TxDesc);
            }
            s->tx_ring_pos[ring] = pos;

            if (fs) {
                frame_len = 0;   /* start of a new frame (single-desc frames only) */
            }
            if (ls && len > 0 && frame_len == 0) {
                /* Single-descriptor frame: forward to the switch ports
                 * selected by tx_portmask (from the CPU port). */
            
                switch_core_forward_ports(s->switch_core, tx_portmask,
                                          buf, len);

                s->isr |= RTL_ISR_TOK;
                rtl8686_gmac_update_irq(s);
            } else if (len > 0) {
                /* Multi-descriptor frames are not modelled; drop remainder. */
            }

            if (pos == base && ring_end) {
                break;
            }
        }
    }
}

/* -----------------------------------------------------------------
 * DMA RX entry point (called by the switch core CPU port)
 *
 * Writes the frame into the RX ring, setting opts3.src_port_num from the
 * source switch port so the driver routes it to the right eth0.X.
 * ----------------------------------------------------------------- */
void rtl8686_gmac_cpu_receive(RTL8686GMACState *s, const uint8_t *buf,
                               size_t size, uint8_t src_port)
{
    RTL8686RxDesc desc;
    uint32_t pos, opts1;

    if (!s->rx_ring_valid || s->rx_ring_base == 0) {
        return;
    }
    if (size > RTL_GMAC_MAX_FRAME) {
        size = RTL_GMAC_MAX_FRAME;
    }
    if (size == 0) {
        return;
    }
    pos = s->rx_ring_pos ? s->rx_ring_pos :
          (s->rx_ring_base & ~0xa0000000u);   /* strip kseg1 mask */

    /* OWN=1 means the descriptor is owned by the NIC (free to fill).
     * OWN=0 means the driver has not recycled it yet. */
    desc.opts1 = rtl8686_ld_be32(pos + offsetof(RTL8686RxDesc, opts1));
    desc.addr  = rtl8686_ld_be32(pos + offsetof(RTL8686RxDesc, addr));
    desc.opts2 = rtl8686_ld_be32(pos + offsetof(RTL8686RxDesc, opts2));
    desc.opts3 = rtl8686_ld_be32(pos + offsetof(RTL8686RxDesc, opts3));

    if (!(desc.opts1 & RTL_RX_DESC_OWN)) {
        /* No free buffer: the driver has not recycled this descriptor.
         * Signal RX overflow (16-bit ISR RER_OVF) so the driver's poll
         * notices and recycles. */
        s->isr |= RTL_ISR_RER_OVF;
        rtl8686_gmac_update_irq(s);
        return;
    }

    s->rx_src_port = src_port;

    desc.addr &= ~0xa0000000u;   /* strip the kseg1 cache mask */

    if (desc.addr != 0) {
        physical_memory_write(desc.addr, buf, size);
    }

    /* Clear OWN (return the buffer to the driver), set FS/LS and the
     * frame length (incl. FCS; the driver subtracts ETH_FCS_LEN).
     * src_port_num sits in opts3[27:31] (5 bits, see facts §9). */
    opts1 = (RTL_RX_DESC_FS | RTL_RX_DESC_LS) |
            ((size + RTL_GMAC_FCS_LEN) & RTL_RX_DESC_LEN_M);
    rtl8686_st_be32(pos + offsetof(RTL8686RxDesc, opts1), opts1);
    rtl8686_st_be32(pos + offsetof(RTL8686RxDesc, opts3),
                    (src_port & RTL_RX_OPTS3_SRCPORT_M) <<
                    RTL_RX_OPTS3_SRCPORT_S);


    /* Advance ring position (16 bytes per descriptor); wrap at the last
     * descriptor (RingEnd, bit 30). */
    if (desc.opts1 & RTL_RX_DESC_RING_END) {
        pos = s->rx_ring_base & ~0xa0000000u;
    } else {
        pos += sizeof(RTL8686RxDesc);
    }
    s->rx_ring_pos = pos;


    s->isr  |= RTL_ISR_RX_OK;
    s->isr1 |= RTL_ISR1_RX;
    rtl8686_gmac_update_irq(s);
}

/* -----------------------------------------------------------------
 * MMIO register access
 * ----------------------------------------------------------------- */
static uint64_t rtl8686_gmac_read(void *opaque, hwaddr addr, unsigned size)
{
    RTL8686GMACState *s = RTL8686_GMAC(opaque);
    uint32_t val;

    /* ISR (0x3e, 16-bit) and ISR1 (0xd8, 32-bit) are write-to-clear:
     * reads return the pending status without clearing it (the driver
     * reads status then writes it back to acknowledge). */
    if (addr == RTL_GMAC_ISR && size == 2) {
        return s->isr;
    }
    if (addr == RTL_GMAC_ISR1 && size == 4) {
        return s->isr1;
    }

    val = rtl8686_reg_get(s, addr);
    /* Trim to the requested access size (memory region handles this, but
     * keep the returned value width-consistent). */
    switch (size) {
    case 1:
        val &= 0xff;
        break;
    case 2:
        val &= 0xffff;
        break;
    default:
        break;
    }
    return val;
}

static void rtl8686_gmac_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    RTL8686GMACState *s = RTL8686_GMAC(opaque);
    uint32_t v = (uint32_t)val;

    switch (addr) {
    case RTL_GMAC_IMR:      /* 16-bit interrupt mask */
        s->imr = v & 0xffff;
        rtl8686_reg_set(s, addr, v);
        rtl8686_gmac_update_irq(s);
        return;
    case RTL_GMAC_ISR:      /* 16-bit status, write-to-clear */
        s->isr &= ~(v & 0xffff);
        rtl8686_reg_set(s, addr, 0);
        rtl8686_gmac_update_irq(s);
        return;
    case RTL_GMAC_IMR0:
        s->imr0 = v;
        rtl8686_reg_set(s, addr, v);
        return;
    case RTL_GMAC_IMR1:
        s->imr1 = v;
        rtl8686_reg_set(s, addr, v);
        rtl8686_gmac_update_irq(s);
        return;
    case RTL_GMAC_ISR1:
        /* 32-bit status, write-to-clear */
        s->isr1 &= ~v;
        rtl8686_reg_set(s, addr, 0);
        rtl8686_gmac_update_irq(s);
        return;
    case RTL_GMAC_TXFDP(0):
    case RTL_GMAC_TXFDP(1):
    case RTL_GMAC_TXFDP(2):
    case RTL_GMAC_TXFDP(3):
    case RTL_GMAC_TXFDP(4): {
        int ring = (addr - RTL_GMAC_TXFDP(0)) / 0x10;
        s->tx_ring_base[ring] = v;
        s->tx_ring_valid[ring] = (v != 0);
        s->tx_ring_pos[ring] = 0;   /* start from base */
        rtl8686_reg_set(s, addr, v);
        return;
    }
    case RTL_GMAC_TXCDO(0):
    case RTL_GMAC_TXCDO(1):
    case RTL_GMAC_TXCDO(2):
    case RTL_GMAC_TXCDO(3):
    case RTL_GMAC_TXCDO(4): {
        int ring = (addr - RTL_GMAC_TXCDO(0)) / 0x10;
        s->tx_ring_pos[ring] = v;
        rtl8686_reg_set(s, addr, v);
        return;
    }
    case RTL_GMAC_RXFDP:
        s->rx_ring_base = v;
        s->rx_ring_valid = (v != 0);
        s->rx_ring_pos = 0;
        rtl8686_reg_set(s, addr, v);
        return;
    case RTL_GMAC_RXCDO:
        /* The driver writes a combined ring/desc value here (e.g. 0xff03)
         * which is not a plain descriptor index; the model tracks its own
         * ring position via the RingEnd markers and the driver's OWN
         * recycling, so this write is stored but does not move the
         * internal position. */
        rtl8686_reg_set(s, addr, v);
        return;
    case RTL_GMAC_RXRINGSIZE:
        s->rx_ring_size = v & 0xffff;
        rtl8686_reg_set(s, addr, v);
        return;
    case RTL_GMAC_RXCPU_DES_NUM:
        s->rx_des_num = v;
        if (!s->rx_ring_size) {
            s->rx_ring_size = (v & 0xffff) ? (v & 0xffff) : 64;
        }
        rtl8686_reg_set(s, addr, v);
        return;
    case RTL_GMAC_IO_CMD:
        /* TX kick: the driver writes iocmd_reg | TX_POLL(bit0) to post
         * queued TX descriptors.  Walk the rings and forward frames. */
        if (v & RTL_IO_CMD_TX_POLL) {
            rtl8686_gmac_tx_start(s);
        }
        rtl8686_reg_set(s, addr, v);
        return;
    default:
        rtl8686_reg_set(s, addr, v);
        break;
    }
}

static const MemoryRegionOps rtl8686_gmac_ops = {
    .read  = rtl8686_gmac_read,
    .write = rtl8686_gmac_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void rtl8686_gmac_reset(Object *obj, ResetType type)
{
    RTL8686GMACState *s = RTL8686_GMAC(obj);

    memset(s->regs, 0, s->reg_size);
    s->imr = 0;
    s->isr = 0;
    s->imr0 = 0;
    s->imr1 = 0;
    s->isr1 = 0;
    s->rx_ring_size = 0;
    s->rx_des_num = 0;
    s->rx_src_port = 0;
    for (int i = 0; i < RTL_GMAC_TX_RINGS; i++) {
        s->tx_ring_base[i] = 0;
        s->tx_ring_pos[i] = 0;
        s->tx_ring_valid[i] = false;
    }
    s->rx_ring_base = 0;
    s->rx_ring_pos = 0;
    s->rx_ring_valid = false;

    qemu_set_irq(s->irq, 0);
}

static void rtl8686_gmac_realize(DeviceState *dev, Error **errp)
{
    RTL8686GMACState *s = RTL8686_GMAC(dev);

    /* Full register window: the flat array backs every MMIO offset so that
     * any write (including U-Boot probing unknown registers) is accepted
     * and can be read back. */
    s->reg_size = RTL8686_GMAC_MMIO_SIZE;
    s->regs = g_malloc0(s->reg_size);

    memory_region_init_io(&s->mmio, OBJECT(s), &rtl8686_gmac_ops, s,
                          TYPE_RTL8686_GMAC, RTL8686_GMAC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq);
}

static void rtl8686_gmac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = rtl8686_gmac_realize;
    rc->phases.enter = rtl8686_gmac_reset;
}

static const TypeInfo rtl8686_gmac_info = {
    .name          = TYPE_RTL8686_GMAC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RTL8686GMACState),
    .class_init    = rtl8686_gmac_class_init,
};

static void rtl8686_gmac_register_types(void)
{
    type_register_static(&rtl8686_gmac_info);
}

type_init(rtl8686_gmac_register_types)