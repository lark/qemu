/*
 * EcoNet EN7523 frame-engine QDMA data path (LAN instance).
 *
 * The vendor stack splits the frame engine in three windows: FE core at
 * 0x1fb50000, the LAN QDMA at 0x1fb54000 and the GDM/GSW MAC registers at
 * 0x1fb58000.  Only the QDMA ring engine needs a real model: it is the
 * point where the guest hands frames to, and takes frames from, the switch.
 *
 * Descriptor layout (32 bytes, little endian, addresses are guest physical):
 *    +0x00  word0  hardware control, unused by the driver
 *    +0x04  word1  bit31 DDONE, bit30 receive overflow, [15:0] length
 *    +0x08  word2  buffer DMA address
 *    +0x0c  word3  next descriptor DMA address (link)
 *    +0x10  16-byte special tag (RX only)
 *
 * The driver fills TX descriptors, clears DDONE, then writes the index of
 * the next descriptor to fill into Q+0x108+0x20*q as the doorbell.  After
 * the hardware has sent a batch it sets DDONE on every descriptor, records
 * the descriptors in the "used pool" table pointed to by Q+0x50 and reports
 * (count << 16) | first in the per-ring completion word Q+0x5c+0x8*q, which
 * is how the driver reclaims the skbs.  RX works the other way around: the
 * driver posts empty buffers (DDONE clear, buffer size in word1[15:0]) and
 * the hardware fills them.
 *
 * Both directions raise the per-group interrupts exported by the device;
 * the board wires them to GIC SPIs 37/55/56/57.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "system/dma.h"
#include "system/memory.h"
#include "hw/net/econet_switch.h"
#include "hw/net/switch_core.h"

#define QDMA_DESC_W1(d) ((d) + 4)
#define QDMA_DESC_TAG(d) ((d) + 16)

/* Descriptor indices are the low 12 bits of the descriptor address. */
#define QDMA_INDEX_SPACE 0x1000

/*
 * The driver reserves two bytes of headroom in every receive buffer so that
 * the IP header lands on a 4-byte boundary (NET_IP_ALIGN), and posts the
 * buffer address as the descriptor word2; the frame therefore starts at
 * word2 + 2, which is where the frame engine has to place it.
 */
#define QDMA_RX_HEADROOM 2

/* Register image slot for a QDMA-relative register. */
#define QDMA_REG(rel) ((ECONET_FE_QDMA_OFFSET + (rel)) / 4)

/*
 * Descriptors are little endian, like everything else the guest hands to the
 * hardware, so they must not be read or written as host-order words.
 */
static bool qdma_read_desc(EconetSwitchState *s, uint32_t addr, uint32_t w[8])
{
    uint8_t raw[ECONET_QDMA_DESC_SIZE];
    int i;

    if (dma_memory_read(&address_space_memory, addr, raw, sizeof(raw),
                        MEMTXATTRS_UNSPECIFIED) != 0) {
        return false;
    }
    for (i = 0; i < ECONET_QDMA_DESC_SIZE / 4; i++) {
        w[i] = ldl_le_p(raw + 4 * i);
    }
    return true;
}

static void qdma_write_l(EconetSwitchState *s, uint32_t addr, uint32_t value)
{
    uint8_t raw[sizeof(uint32_t)];

    stl_le_p(raw, value);
    dma_memory_write(&address_space_memory, addr, raw, sizeof(raw),
                     MEMTXATTRS_UNSPECIFIED);
}

/*
 * Recompute the four interrupt groups from the sticky status bits and the
 * per-group masks the driver programmed.
 */
static void qdma_update_irqs(EconetSwitchState *s)
{
    int g;

    for (g = 0; g < 4; g++) {
        uint32_t mask = s->regs[QDMA_REG(0x28 + 8 * g)];
        uint32_t tx_mask = mask & 0xffff;
        /*
         * The RX enable bits live in the low half of the second group
         * register only.  qdma_disable_rxpkt_int() clears exactly those
         * bits while NAPI polls a ring, so the line must drop even though
         * the high halves of both registers still carry the ring binding.
         */
        uint32_t rx_mask = s->regs[QDMA_REG(0x2c + 8 * g)] & 0xffff;
        bool pending = (s->qdma.status_tx & tx_mask) ||
                       (s->qdma.status_rx & rx_mask);

        qemu_set_irq(s->irq[g], pending);
    }
}

/*
 * Complete a batch of transmitted descriptors and publish it through the
 * used pool so that qdma_bm_transmit_done() can reclaim the skbs.  The driver
 * reads one completion word at Q+0x5c, takes the ring from the used-pool
 * entry and indexes that table with a ten-bit mask, so both the word and the
 * slot index are fixed by the hardware, not by the ring number.
 */
static void qdma_tx_complete(EconetSwitchState *s, unsigned ring,
                             uint32_t first, uint32_t count)
{
    uint32_t i;

    if (!count) {
        return;
    }

    for (i = 0; i < count; i++) {
        uint32_t idx = (first + i) & (QDMA_INDEX_SPACE - 1);

        if (s->qdma.used_pool) {
            qdma_write_l(s, s->qdma.used_pool +
                         ((first + i) & QDMA_USED_POOL_MASK) * 4,
                         (ring << 16) | idx);
        }
    }

    s->regs[QDMA_REG(ECONET_QDMA_TX_DONE)] = (count << 16) | first;
    s->qdma.status_tx |= 1u;
    qdma_update_irqs(s);
}

/*
 * Send the descriptors the driver queued since the last doorbell.  The ring
 * is consumed in order from the hardware index up to the descriptor the
 * doorbell points to; a descriptor that is already complete ends the batch.
 */
static void qdma_tx_kick(EconetSwitchState *s, unsigned ring, uint32_t idx)
{
    EconetQdmaRing *r = &s->qdma.tx[ring];
    uint32_t cursor = idx & (QDMA_INDEX_SPACE - 1);
    uint32_t first = 0;
    uint32_t sent = 0;
    int guard;

    r->cursor = cursor;
    if (!r->base) {
        return;
    }

    /*
     * The ring length is not programmed anywhere the model can read: the
     * driver's producer index wraps to zero on the first descriptor of a new
     * lap, which gives the ring length.
     */
    if (cursor == 0 && r->didx != 0) {
        r->count = r->didx;
        r->didx = 0;
    }

    for (guard = 0; guard < ECONET_QDMA_DESC_LIMIT; guard++) {
        uint32_t w[8];
        uint32_t addr;
        uint32_t len;

        if (r->didx == cursor) {
            break;              /* nothing queued since the last doorbell */
        }
        if (r->count && r->didx >= r->count) {
            r->didx = 0;
            if (r->didx == cursor) {
                break;
            }
        }

        addr = r->base + r->didx * ECONET_QDMA_DESC_SIZE;
        if (!qdma_read_desc(s, addr, w)) {
            break;
        }
        if (w[1] & ECONET_QDMA_DDONE) {
            break;
        }

        len = w[1] & ECONET_QDMA_LEN_MASK;
        if (!w[2] || len < 14 || len > 2048) {
            break;
        }
        {
            uint8_t frame[2048];

            if (dma_memory_read(&address_space_memory, w[2], frame, len,
                                MEMTXATTRS_UNSPECIFIED) == 0) {
                econet_switch_cpu_transmit(s, frame, len);
            }
        }

        qdma_write_l(s, QDMA_DESC_W1(addr), w[1] | ECONET_QDMA_DDONE);
        if (!sent) {
            first = r->didx;
        }
        sent++;
        r->didx++;
        if (r->count && r->didx == r->count) {
            r->didx = 0;
        }
    }

    qdma_tx_complete(s, ring, first, sent);
}

/*
 * Encode the RX special-tag words (descriptor words 4..7) for the ingress
 * port.  macEN7512STagRemove() takes the low three bits of bits [29:14] of the
 * first word as the switch port and looks it up in lan_port_map[], whose
 * entries are the switch ports the board uses (1..4 on this board), so the tag
 * carries the panel port number, which is also the core port number.  Ports
 * the driver has no mapping entry for fall back to eth0, and the three-bit
 * field cannot express a port number of 8 at all; both are hardware limits.
 */
static void qdma_rx_stag_encode(uint8_t stag[4 * sizeof(uint32_t)],
                                unsigned core_port)
{
    memset(stag, 0, 4 * sizeof(uint32_t));
    stl_le_p(stag, ((uint32_t)core_port & 7) << 14);
}

/*
 * Deliver one frame into the RX ring at the hardware consumer index.  The
 * driver posts empty buffers (DDONE clear, buffer size in word1) and the
 * hardware fills them in descriptor order.  Returns false when this ring
 * cannot take the frame, so the caller can try the next one.
 */
static bool qdma_rx_deliver(EconetSwitchState *s, unsigned ring,
                            const uint8_t *buf, size_t len, uint8_t src_port)
{
    EconetQdmaRing *r = &s->qdma.rx[ring];
    uint32_t w[8];
    uint32_t addr;
    uint32_t bufsz;
    /*
     * Staging area for the tag strip.  It must live until the DMA write
     * completes, so it cannot be scoped to the branch that fills it.
     */
    uint8_t staging[SWITCH_CORE_MAX_FRAME];
    uint8_t stag[4 * sizeof(uint32_t)];

    if (!r->base || !r->count || r->didx >= r->count) {
        return false;
    }

    addr = r->base + r->didx * ECONET_QDMA_DESC_SIZE;
    if (!qdma_read_desc(s, addr, w)) {
        return false;
    }
    if (w[1] & ECONET_QDMA_DDONE) {
        return false;
    }

    bufsz = w[1] & ECONET_QDMA_LEN_MASK;
    if (!w[2] || bufsz < len + QDMA_RX_HEADROOM) {
        return false;
    }

    /*
     * Frames copied to the CPU port carry the 802.1Q tag of the VLAN the
     * ingress port belongs to.  In special-tag mode the frame engine strips
     * that header, but only when the tag names the ingress port's own PVID:
     * a tag carrying any other VID is kept, because it is the only record of
     * the VLAN the frame came from.  Without a known ingress port the tag is
     * stripped unconditionally.
     */
    if (len >= 16 && buf[12] == 0x81 && buf[13] == 0x00) {
        bool strip = true;

        if (src_port < s->core.num_ports) {
            uint16_t vid = ((buf[14] & 0x0f) << 8) | buf[15];

            strip = vid == s->core.ports[src_port].pvid;
        }
        if (strip) {
            if (len > sizeof(staging)) {
                return false;
            }
            memcpy(staging, buf, 12);
            memcpy(staging + 12, buf + 16, len - 16);
            buf = staging;
            len -= 4;
        }
    }

    qdma_rx_stag_encode(stag, src_port);
    w[1] = (w[1] & ~ECONET_QDMA_LEN_MASK) | (len & ECONET_QDMA_LEN_MASK);
    w[1] |= ECONET_QDMA_DDONE;
    w[1] &= ~ECONET_QDMA_RX_OVERFLOW;

    if (dma_memory_write(&address_space_memory, w[2] + QDMA_RX_HEADROOM, buf,
                         len, MEMTXATTRS_UNSPECIFIED) != 0) {
        return false;
    }
    if (dma_memory_write(&address_space_memory,
                         QDMA_DESC_TAG(addr), stag, sizeof(stag),
                         MEMTXATTRS_UNSPECIFIED) != 0) {
        return false;
    }
    qdma_write_l(s, QDMA_DESC_W1(addr), w[1]);

    r->didx = (r->didx + 1) % r->count;
    /* Mirror the hardware consumer index for the driver's debug reads. */
    s->regs[QDMA_REG(ECONET_QDMA_RX_DMAIDX(ring))] = r->didx;
    s->qdma.status_rx |= 1u << ring;
    qdma_update_irqs(s);
    return true;
}

void econet_fe_receive(EconetSwitchState *s, uint8_t src_port,
                       const uint8_t *buf, size_t len)
{
    int ring;

    if (!s->core.enabled) {
        return;
    }

    /*
     * The driver posts several RX rings (one per traffic class) and any of
     * them may be the one with buffers available, so try every ring and stop
     * at the first one that takes the frame.
     */
    for (ring = 0; ring < ECONET_QDMA_RX_RINGS; ring++) {
        if (qdma_rx_deliver(s, ring, buf, len, src_port)) {
            return;
        }
    }
}

bool econet_fe_is_qdma_offset(hwaddr offset)
{
    return offset >= ECONET_FE_QDMA_OFFSET &&
           offset < ECONET_FE_QDMA_OFFSET + ECONET_FE_QDMA_SIZE;
}

uint64_t econet_fe_read(EconetSwitchState *s, hwaddr offset)
{
    uint32_t rel = offset - ECONET_FE_QDMA_OFFSET;
    int i;

    /*
     * The DSCP update control word (QDMA base + 0x1000) is handled by
     * econet_switch_read() before the QDMA window is dispatched here, so it
     * has no case of its own.
     */
    switch (rel) {
    case ECONET_QDMA_STATUS_TX:
        return s->qdma.status_tx;
    case ECONET_QDMA_STATUS_RX:
        return s->qdma.status_rx;
    default:
        break;
    }

    for (i = 0; i < ECONET_QDMA_TX_RINGS; i++) {
        if (rel == ECONET_QDMA_TX_DMAIDX(i)) {
            return s->qdma.tx[i].didx;
        }
    }
    for (i = 0; i < ECONET_QDMA_RX_RINGS; i++) {
        if (rel == ECONET_QDMA_RX_DMAIDX(i)) {
            return s->regs[offset / 4] & (QDMA_INDEX_SPACE - 1);
        }
    }

    return s->regs[offset / 4];
}

void econet_fe_write(EconetSwitchState *s, hwaddr offset, uint64_t value)
{
    uint32_t rel = offset - ECONET_FE_QDMA_OFFSET;
    uint32_t val = value;
    int i;

    switch (rel) {
    case ECONET_QDMA_STATUS_TX:
        s->qdma.status_tx &= ~val;
        qdma_update_irqs(s);
        return;
    case ECONET_QDMA_STATUS_RX:
        s->qdma.status_rx &= ~val;
        qdma_update_irqs(s);
        return;
    case ECONET_QDMA_USED_POOL:
        s->qdma.used_pool = val;
        break;
    case ECONET_QDMA_USED_LEN:
        s->qdma.used_len = val;
        break;
    default:
        break;
    }

    for (i = 0; i < ECONET_QDMA_TX_RINGS; i++) {
        if (rel == ECONET_QDMA_TX_BASE(i)) {
            s->qdma.tx[i].base = val;
            s->regs[offset / 4] = val;
            return;
        }
        if (rel == ECONET_QDMA_TX_IDX(i)) {
            s->regs[offset / 4] = val;
            qdma_tx_kick(s, i, val & (QDMA_INDEX_SPACE - 1));
            return;
        }
    }

    for (i = 0; i < ECONET_QDMA_RX_RINGS; i++) {
        if (rel == ECONET_QDMA_RX_BASE(i)) {
            s->qdma.rx[i].base = val;
            s->regs[offset / 4] = val;
            return;
        }
        if (rel == ECONET_QDMA_RX_CNT(i)) {
            s->qdma.rx[i].count = val & 0x1fff;
            s->regs[offset / 4] = val;
            return;
        }
        if (rel == ECONET_QDMA_RX_IDX(i)) {
            /*
             * The driver records the slot of the last descriptor it posted
             * here, so the hardware consumes the slot that follows it.
             * This also tells the model where the initial ring cursor is:
             * the driver primes the ring backwards on purpose.
             */
            if (s->qdma.rx[i].count) {
                s->qdma.rx[i].didx =
                    ((val & (QDMA_INDEX_SPACE - 1)) + 1) %
                    s->qdma.rx[i].count;
            }
            s->regs[offset / 4] = val;
            return;
        }
    }

    s->regs[offset / 4] = val;

    /* A mask write may enable an already pending interrupt. */
    if (rel >= 0x28 && rel < 0x48) {
        qdma_update_irqs(s);
    }
}

void econet_fe_reset(EconetSwitchState *s)
{
    int g;

    memset(&s->qdma, 0, sizeof(s->qdma));
    for (g = 0; g < 4; g++) {
        qemu_set_irq(s->irq[g], 0);
    }
}

/* Recompute the interrupt lines after the ring state has been migrated. */
void econet_fe_post_load(EconetSwitchState *s)
{
    qdma_update_irqs(s);
}

/* -----------------------------------------------------------------
 * PPE flow table and hardware offload
 * ----------------------------------------------------------------- */

static inline uint32_t ppe_ld32(const uint8_t *e, unsigned off)
{
    return ldl_le_p(e + off);
}

static inline void ppe_st32(uint8_t *e, unsigned off, uint32_t value)
{
    stl_le_p(e + off, value);
}

static inline uint16_t ppe_ld16(const uint8_t *e, unsigned off)
{
    return lduw_le_p(e + off);
}

/*
 * Execute one staging-window command.  The driver fills the window and then
 * writes the command register; the transfer is instantaneous in this model,
 * which is what the "bit 31 set means done" read-back implies.
 */
void econet_fe_ppe_cmd(EconetSwitchState *s, uint32_t value)
{
    unsigned idx = (value >> 8) & 0xffff;
    unsigned i;

    if (idx >= ECONET_PPE_ENTRIES) {
        return;
    }

    if (value & 6) {
        /* Store the staging window as entry `idx` (3), or dual entry (7). */
        for (i = 0; i < ECONET_PPE_WORDS; i++) {
            ppe_st32(s->ppe_foe[idx], 4 * i,
                     s->regs[(ECONET_FE_PPE_DATA + 4 * i) / sizeof(uint32_t)]);
        }
        if ((ppe_ld32(s->ppe_foe[idx], ECONET_PPE_IB1) &
             ECONET_PPE_IB1_STATE_MASK) == ECONET_PPE_IB1_BOUND) {
            s->ppe_bound[idx / 8] |= 1u << (idx % 8);
        } else {
            s->ppe_bound[idx / 8] &= ~(1u << (idx % 8));
        }
        /* A cache line changed, so the DRAM index may be stale. */
        s->ppe_dram_refresh_ns = 0;
    } else if (value & 1) {
        /* Load entry `idx` into the staging window. */
        for (i = 0; i < ECONET_PPE_WORDS; i++) {
            s->regs[(ECONET_FE_PPE_DATA + 4 * i) / sizeof(uint32_t)] =
                ppe_ld32(s->ppe_foe[idx], 4 * i);
        }
    }

    s->regs[ECONET_FE_PPE_CMD / sizeof(uint32_t)] = value;
}

typedef struct PpeFlow {
    unsigned ip_off;
    unsigned l4_off;
    uint32_t src;
    uint32_t dst;
    uint16_t sport;
    uint16_t dport;
    uint8_t proto;
} PpeFlow;

/* Parse the IPv4 five-tuple of a frame, skipping one 802.1Q tag. */
static bool ppe_flow_parse(const uint8_t *buf, size_t len, PpeFlow *f)
{
    size_t off = 14;   /* ethernet header */
    unsigned ihl;
    uint16_t ethertype;
    uint16_t frag;

    if (len < off + 20) {
        return false;
    }
    ethertype = (buf[12] << 8) | buf[13];
    if (ethertype == 0x8100) {
        off += 4;
        if (len < off + 20) {
            return false;
        }
        ethertype = (buf[16] << 8) | buf[17];
    }
    if (ethertype != 0x0800) {
        return false;
    }

    ihl = (buf[off] & 0xf) * 4;
    frag = ((buf[off + 6] << 8) | buf[off + 7]) & 0x1fff;
    if (ihl < 20 || frag != 0) {
        /* Only the first fragment carries the transport header. */
        return false;
    }
    f->ip_off = off;
    f->l4_off = off + ihl;
    f->proto = buf[off + 9];
    if (f->proto != IPPROTO_TCP && f->proto != IPPROTO_UDP) {
        return false;
    }
    if (f->l4_off + 4 > len) {
        return false;
    }
    f->src = ldl_be_p(buf + off + 12);
    f->dst = ldl_be_p(buf + off + 16);
    f->sport = lduw_be_p(buf + f->l4_off);
    f->dport = lduw_be_p(buf + f->l4_off + 2);
    return true;
}

/* Recompute the IPv4 header checksum after a rewrite. */
static void ppe_fix_ip_checksum(uint8_t *ip, unsigned ihl)
{
    uint32_t sum = 0;
    unsigned i;

    ip[10] = ip[11] = 0;
    for (i = 0; i < ihl; i += 2) {
        sum += (ip[i] << 8) | ip[i + 1];
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    sum = ~sum & 0xffff;
    ip[10] = sum >> 8;
    ip[11] = sum & 0xff;
}

/* Recompute the transport checksum over the pseudo header and payload. */
static void ppe_fix_l4_checksum(uint8_t *buf, size_t len, const PpeFlow *f)
{
    uint8_t *ip = buf + f->ip_off;
    unsigned ihl = (ip[0] & 0xf) * 4;
    size_t l4len = ((ip[2] << 8) | ip[3]) - ihl;
    size_t i;
    unsigned csum_off = f->proto == IPPROTO_TCP ? 16 : 6;
    uint32_t sum = 0;

    if (l4len < 8 || f->l4_off + l4len > len) {
        return;
    }

    buf[f->l4_off + csum_off] = 0;
    buf[f->l4_off + csum_off + 1] = 0;
    /* Pseudo header: source, destination, protocol, transport length. */
    sum += lduw_be_p(ip + 12) + lduw_be_p(ip + 14);
    sum += lduw_be_p(ip + 16) + lduw_be_p(ip + 18);
    sum += f->proto + l4len;
    for (i = 0; i < l4len; i += 2) {
        unsigned v = buf[f->l4_off + i] << 8;
        if (i + 1 < l4len) {
            v |= buf[f->l4_off + i + 1];
        }
        sum += v;
    }
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    sum = ~sum & 0xffff;
    buf[f->l4_off + csum_off] = sum >> 8;
    buf[f->l4_off + csum_off + 1] = sum & 0xff;
}

/* Copy the destination/source MAC of an entry into a frame. */
static void ppe_get_mac(const uint8_t *e, unsigned off, uint8_t *mac)
{
    uint32_t hi = ppe_ld32(e, off);
    uint16_t lo = ppe_ld16(e, off + 4);

    mac[0] = hi >> 24;
    mac[1] = hi >> 16;
    mac[2] = hi >> 8;
    mac[3] = hi;
    mac[4] = lo >> 8;
    mac[5] = lo;
}

/*
 * Match an entry against the parsed flow.  `forward` reports whether the
 * frame travels in the entry's original direction (tuple A) or the reverse
 * one (tuple B).
 */
static bool ppe_entry_match(const uint8_t *e, const PpeFlow *f, bool *forward)
{
    uint32_t ib1 = ppe_ld32(e, ECONET_PPE_IB1);

    if (((ib1 & ECONET_PPE_IB1_TYPE_MASK) >> ECONET_PPE_IB1_TYPE_SHIFT) !=
        ECONET_PPE_IB1_TYPE_IPV4) {
        return false;
    }
    if (ppe_ld32(e, ECONET_PPE_IP_SRC) == f->src &&
        ppe_ld32(e, ECONET_PPE_IP_DST) == f->dst &&
        ppe_ld16(e, ECONET_PPE_SPORT) == f->sport &&
        ppe_ld16(e, ECONET_PPE_DPORT) == f->dport) {
        *forward = true;
        return true;
    }
    if (ppe_ld32(e, ECONET_PPE_NAT_SRC) == f->src &&
        ppe_ld32(e, ECONET_PPE_NAT_DST) == f->dst &&
        ppe_ld16(e, ECONET_PPE_NAT_SPORT) == f->sport &&
        ppe_ld16(e, ECONET_PPE_NAT_DPORT) == f->dport) {
        *forward = false;
        return true;
    }
    return false;
}

/*
 * Rewrite the frame with the entry's translated tuple, count it and send it
 * out of the port named by IB2.  Returns false when the entry is not usable,
 * in which case the caller keeps looking.
 */
static bool ppe_entry_forward(EconetSwitchState *s, uint8_t *e,
                              const uint8_t *buf, size_t len,
                              const PpeFlow *f, bool forward)
{
    uint8_t frame[SWITCH_CORE_MAX_FRAME];
    uint32_t ib1 = ppe_ld32(e, ECONET_PPE_IB1);
    uint32_t src, dst, packets;
    uint16_t sport, dport;
    unsigned dp;

    dp = (ppe_ld32(e, ECONET_PPE_IB2) & ECONET_PPE_IB2_DP_MASK) >>
         ECONET_PPE_IB2_DP_SHIFT;
    /* IB2 carries the chip port of the egress front-panel port. */
    if (dp >= ECONET_PANEL_PORTS) {
        return false;
    }

    if (forward) {
        src = ppe_ld32(e, ECONET_PPE_NAT_SRC);
        dst = ppe_ld32(e, ECONET_PPE_NAT_DST);
        sport = ppe_ld16(e, ECONET_PPE_NAT_SPORT);
        dport = ppe_ld16(e, ECONET_PPE_NAT_DPORT);
    } else {
        src = ppe_ld32(e, ECONET_PPE_IP_SRC);
        dst = ppe_ld32(e, ECONET_PPE_IP_DST);
        sport = ppe_ld16(e, ECONET_PPE_SPORT);
        dport = ppe_ld16(e, ECONET_PPE_DPORT);
    }

    memcpy(frame, buf, len);
    stl_be_p(frame + f->ip_off + 12, src);
    stl_be_p(frame + f->ip_off + 16, dst);
    stw_be_p(frame + f->l4_off, sport);
    stw_be_p(frame + f->l4_off + 2, dport);
    if (frame[f->ip_off + 8] > 1) {
        frame[f->ip_off + 8]--;
    }
    ppe_fix_ip_checksum(frame + f->ip_off, (frame[f->ip_off] & 0xf) * 4);
    ppe_fix_l4_checksum(frame, len, f);

    /*
     * Layer-2 rewrite.  The table stores the new destination and source MAC;
     * a zero MAC means the entry keeps the value already in the frame.
     */
    if (ppe_ld32(e, ECONET_PPE_DMAC) != 0 ||
        ppe_ld16(e, ECONET_PPE_DMAC + 4) != 0) {
        ppe_get_mac(e, ECONET_PPE_DMAC, frame);
    }
    if (ppe_ld32(e, ECONET_PPE_SMAC) != 0 ||
        ppe_ld16(e, ECONET_PPE_SMAC + 4) != 0) {
        ppe_get_mac(e, ECONET_PPE_SMAC, frame + 6);
    }

    /* Account the frame in the entry's 16-bit packet counter. */
    packets = ((ib1 & ECONET_PPE_IB1_PKTS_MASK) >> 8) + 1;
    ppe_st32(e, ECONET_PPE_IB1,
             (ib1 & ~ECONET_PPE_IB1_PKTS_MASK) | ((packets & 0xffff) << 8));

    s->ppe_hits++;
    switch_core_forward_ports(&s->core, 1u << ECONET_SW_TO_PANEL(dp), frame,
                              len);
    return true;
}

/* Look the flow up in the 512-entry SRAM cache. */
static bool ppe_sram_lookup(EconetSwitchState *s, const uint8_t *buf,
                            size_t len, const PpeFlow *f)
{
    unsigned idx;

    for (idx = 0; idx < ECONET_PPE_ENTRIES; idx++) {
        bool forward;

        if (!(s->ppe_bound[idx / 8] & (1u << (idx % 8)))) {
            continue;
        }
        if (ppe_entry_match(s->ppe_foe[idx], f, &forward) &&
            ppe_entry_forward(s, s->ppe_foe[idx], buf, len, f, forward)) {
            return true;
        }
    }
    return false;
}

/*
 * Rebuild the index of bound entries in the 16K-entry table kept in guest
 * memory.  The hardware uses its internal hash to find one entry; the model
 * reads the table the driver programmed instead.
 */
static void ppe_dram_refresh(EconetSwitchState *s)
{
    uint8_t buf[64 * ECONET_PPE_ENTRY_SIZE];   /* 4 KiB of entries */
    uint32_t base = s->regs[ECONET_FE_PPE_TB_BASE / sizeof(uint32_t)] & ~0x3f;
    unsigned n, i;

    s->ppe_dram_index_num = 0;
    s->ppe_dram_refresh_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!base || !(s->regs[ECONET_FE_PPE_TB_CFG / sizeof(uint32_t)] &
                   ECONET_PPE_TB_CFG_DRAM)) {
        return;
    }

    for (n = 0; n < ECONET_PPE_DRAM_ENTRIES; n += 64) {
        if (s->ppe_dram_index_num >= ECONET_PPE_DRAM_INDEX_MAX) {
            break;
        }
        if (dma_memory_read(&address_space_memory,
                            (hwaddr)base + (hwaddr)n * ECONET_PPE_ENTRY_SIZE,
                            buf, sizeof(buf),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return;
        }
        for (i = 0; i < 64; i++) {
            const uint8_t *e = buf + i * ECONET_PPE_ENTRY_SIZE;

            if ((ppe_ld32(e, ECONET_PPE_IB1) & ECONET_PPE_IB1_STATE_MASK) !=
                ECONET_PPE_IB1_BOUND) {
                continue;
            }
            if (s->ppe_dram_index_num >= ECONET_PPE_DRAM_INDEX_MAX) {
                break;
            }
            s->ppe_dram_index[s->ppe_dram_index_num++] = n + i;
        }
    }
}

/* Look the flow up in the DRAM table through the bound-entry index. */
static bool ppe_dram_lookup(EconetSwitchState *s, const uint8_t *buf,
                            size_t len, const PpeFlow *f)
{
    uint8_t entry[ECONET_PPE_ENTRY_SIZE];
    uint32_t base;
    unsigned i;
    bool forward;

    if (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->ppe_dram_refresh_ns >=
        ECONET_PPE_DRAM_REFRESH_NS) {
        ppe_dram_refresh(s);
    }
    base = s->regs[ECONET_FE_PPE_TB_BASE / sizeof(uint32_t)] & ~0x3f;
    if (!base || !s->ppe_dram_index_num) {
        return false;
    }

    for (i = 0; i < s->ppe_dram_index_num; i++) {
        hwaddr addr = (hwaddr)base +
                      (hwaddr)s->ppe_dram_index[i] * ECONET_PPE_ENTRY_SIZE;

        if (dma_memory_read(&address_space_memory, addr, entry, sizeof(entry),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            continue;
        }
        if (!ppe_entry_match(entry, f, &forward)) {
            continue;
        }
        if (!ppe_entry_forward(s, entry, buf, len, f, forward)) {
            continue;
        }
        /* Give the counter update back to the driver's table copy. */
        dma_memory_write(&address_space_memory, addr, entry, sizeof(entry),
                         MEMTXATTRS_UNSPECIFIED);
        return true;
    }
    return false;
}

/*
 * Look up an ingress frame in the flow tables.  A hit is rewritten and sent
 * out of the entry's port, bypassing the CPU exactly like the hardware does;
 * a miss returns false and the frame takes the normal slow path.
 */
bool econet_fe_ppe_offload(EconetSwitchState *s, const uint8_t *buf, size_t len)
{
    PpeFlow f;

    if (!(s->regs[ECONET_FE_PPE_FLOW_CFG / sizeof(uint32_t)] &
          ECONET_PPE_FLOW_FOE_EN)) {
        return false;
    }
    if (len > SWITCH_CORE_MAX_FRAME || !ppe_flow_parse(buf, len, &f)) {
        return false;
    }
    if (ppe_sram_lookup(s, buf, len, &f)) {
        return true;
    }
    return ppe_dram_lookup(s, buf, len, &f);
}
