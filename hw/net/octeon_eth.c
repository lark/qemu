/*
 * Octeon CN61xx/CN71xx network data-plane model (TYPE_OCTEON_ETH)
 *
 * A QOM SysBus device encapsulating the Octeon SoC's guest-facing NIC
 * (agl / eth):
 *
 *   - GMX / AGL CSR windows the kernel cvm_oct / SGMII helpers poll during
 *     link bring-up (see include/hw/net/octeon_eth.h for the register map).
 *   - FPA1 NCB DID-space free-pool allocator: pool0 holds the guest's packet
 *     buffers, pool1 the WQEs.  alloc = 8-byte load at pool base (pop), free
 *     = store at [base | phys(buffer)] (push).  Buffers are guest-owned
 *     (__alloc_skb slab objects), never fabricated by the emulator.
 *   - POW work-queue (workq15) with the WQ_INT latch / CIU line, fed by the
 *     host-NIC RX path and drained by the guest get-work reads and the
 *     platform's ioBDMA get-work SENDSINGLE.
 *   - PKO doorbell TX: a store to the DID 0x52 doorbell consumes len command
 *     words from the shared cvmx_cmd_queues block and sends the frame out.
 *
 * All CSR accesses from the guest are 64-bit big-endian `ld`/`sd`
 * (cvmx_read_csr / cvmx_write_csr); CSR storage is raw big-endian bytes so
 * sub-64-bit accesses still read back what was written.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "system/memory.h"
#include "system/physmem.h"
#include "system/address-spaces.h"
#include "qom/object.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "net/net.h"
#include "hw/net/octeon_eth.h"

/* I/O / monitor clock rate (800 MHz).  Must match the platform's OCTEON_IO_HZ
 * so the FPA/IPD clock counters stay ratio-consistent. */
#define OCTEON_ETH_IO_HZ  800000000ULL

/* GMXX_PRTX_* block layout (CN61xx big-endian bitfields, LSB = bit0). */
#define OCTEON_ETH_PRT_CFG_OFF    0x10ULL   /* GMXX_PRTX_CFG stride 0x800 */
#define OCTEON_ETH_PRT_CFG_STRIDE 0x800ULL
#define OCTEON_ETH_PRT_CFG_IDLE   (BIT(12) | BIT(13))  /* rx_idle|tx_idle */

/* GMX0 block per-port layout (base 0x1000, stride 0x400). */
#define OCTEON_ETH_GMX0_PORT_OFF   0x1000ULL
#define OCTEON_ETH_GMX0_PORT_STRIDE 0x400ULL
#define OCTEON_ETH_GMX0_CFG_OFF    0x0ULL
#define OCTEON_ETH_GMX0_RX_INT_OFF 0x8ULL
#define OCTEON_ETH_GMX0_TX_INT_EN_OFF 0x40ULL
#define OCTEON_ETH_GMX0_LINK_OFF   0x78ULL
#define OCTEON_ETH_GMX0_PORTS      4

#define OCTEON_ETH_GMX0_CFG_INIT      BIT(15)   /* self-clearing init bit */
#define OCTEON_ETH_GMX0_RX_INT_LINK   BIT(5)    /* link status change */
#define OCTEON_ETH_GMX0_LINK_UP       BIT(9)    /* 1000base-X link up */

#define OCTEON_ETH_GMX_PRT_SIZE   0x10000ULL
#define OCTEON_ETH_GMX0_SIZE      0x10000ULL
#define OCTEON_ETH_AGL_SIZE       0x10000ULL
/* The GMX/AGL container spans the whole MIO window (matches MIO_WINDOW_SIZE);
 * only the three blocks below are mapped inside it. */
#define OCTEON_ETH_MIO_SIZE       0x100000000ULL

/* One CSR window: raw big-endian byte storage plus the sticky/self-clearing
 * bit behaviour attached to a few offsets. */
typedef struct OcteonEthBlock {
    uint8_t *storage;
    bool is_gmx0;
} OcteonEthBlock;

/*
 * FPA1 (legacy CN38xx) NCB DID-space Free Pool Allocator model.
 *
 * alloc(pool):   an 8-byte READ  of phys CVMX_ADDR_DID(CVMX_FULL_DID(FPA,pool))
 *                = 0x8001280000000000 | (pool << 40), offset 0, pops a buffer.
 * free(ptr,...): an 8-byte STORE to CVMX_ADDR_DID(...) | phys(ptr), i.e.
 *                offset = the buffer's physical address, pushes it.
 *                (the stored value is a size/cache-line count, not an addr)
 */
#define FPA_DID_BASE        0x1280000000000ULL      /* CVMX_ADDR_DID(FPA,pool0) phys */
#define FPA_DID_WINDOW      0x10000000ULL           /* 256MB phys window per pool */
#define FPA_DID_CLK_COUNT   0xF0ULL                 /* CVMX_FPA_CLK_COUNT = pool0+0xF0 */
#define FPA_POOLS           8
#define FPA_BUF_SIZE        0x800                   /* 2048-byte packet buffers */
/* Free-list ring capacity per FPA pool, far above the guest's true free-buffer
 * population so oct_fpa_free() never drops a genuine cvmx_fpa_free return (a
 * dropped free would strand a buffer the guest still believes is pooled). */
#define FPA_STACK_DEPTH     8192

/* Per-pool free-list: a ring of outstanding buffer phys, fed exclusively by
 * guest pushes (cvmx_fpa_free via the FPA1 DID store).  Buffers are
 * guest-owned, never fabricated by the emulator. */
typedef struct {
    uint64_t slot[FPA_STACK_DEPTH];
    unsigned ridx;   /* next pop index */
    unsigned widx;   /* next push index */
    unsigned count;
    OcteonEthState *dev;   /* owning device (flush hook) */
} OctFpaPool;

#define OCT_POOL0_TARGET   1024   /* driver target depth for pool0 */

/*
 * PKO command-queue state descriptor (executive/cvmx-cmd-queue.h, BE):
 *   Word0 (st+0): fpa_pool[15:0] | base_paddr[47:0]
 *   Word1 (st+8): index[31:0] | max_depth[15:0] | pool_size_m1[15:0]
 * The guest xmit path writes the command words at base_paddr + index*8
 * (incrementing index), then rings the doorbell.  The state slot is selected
 * by the doorbell QUEUE field -> __cvmx_cmd_queue_get_index(queue); the
 * "state[]" array follows a lock[] array of 768 entries (16 bytes each) in
 * the shared block, so it starts at 768*16 = 0x3000.
 */
#define PKO_DID_BASE        0x1520000000000ULL  /* CVMX_OCT_DID_PKT_SEND=0x52 */
#define PKO_DID_WINDOW      0x400000ULL         /* covers 9-bit port<<12 | 9-bit queue<<3 */
#define PKO_CMDQ_STATE_OFF  0x3000
#define OCT_CMDQ_STATE_PTR_PHYS 0x854f80ULL
#define OCT_POW_IPD_AGL_PORT 24ULL
#define OCT_POW_BIST_STAT_PHYS 0x16700000003f8ULL
#define PKO_CMDQ_INDEX(queue) \
    ((((queue) & 0xf) << 4) | (((queue) >> 4) & 0xf))

/*
 * POW (Packet Order Work) get-work / tag-switch DID space.
 *
 * The NAPI poll runs cvmx_pow_work_request_sync(CVMX_POW_NO_WAIT), an 8-byte
 * load against DID TAG_SWTAG (0x60); after the XKPHYS-segment strip it lands
 * at phys 0x1600000000000 (NO_WAIT -> offset 0, WAIT -> offset 8).  Groups
 * are inserted into [36:39], so the window must cover up to 0xF<<36.
 */
#define POW_DID_BASE        0x1600000000000ULL
#define POW_DID_WINDOW      0x100000000000ULL

/* RX POW work-queue: WQE phys addresses deposited by the host NIC receive
 * path and consumed by the guest through the sync get-work load or the async
 * ioBDMA SENDSINGLE.  workq15 maps to CIU line 15 (irq.h: WORKQ0=irq 9). */
#define POW_CIU_LINE        15
#define POW_Q_DEPTH         64

/* RX backpressure high-water: once this many work items are pending in the
 * POW queue, the MAC drops incoming frames at the receiver (before allocating
 * any buffer), keeping the queue within one guest NAPI poll budget so every
 * poll batch drains and recycles its WQEs. */
#define RX_HIWATER   (POW_Q_DEPTH / 4)

struct OcteonEthState {
    SysBusDevice parent_obj;

    /* GMX / AGL CSR windows, grouped in a container at absolute MIO offsets;
     * the platform maps the container at MIO offset 0. */
    OcteonEthBlock gmx_prt;
    OcteonEthBlock gmx0;
    OcteonEthBlock agl;
    MemoryRegion gmx_prt_mr;
    MemoryRegion gmx0_mr;
    MemoryRegion agl_mr;
    MemoryRegion mio;

    /* FPA1 free pools (pool0 = packet buffers, pool1 = WQEs). */
    OctFpaPool fpa_pool[FPA_POOLS];

    /* POW RX work-queue + workq15 interrupt latches. */
    uint64_t pow_wqe[POW_Q_DEPTH];
    unsigned pow_rr;   /* next slot the guest consumes */
    unsigned pow_ww;   /* next slot RX deposits into */
    uint64_t pow_irq_en;    /* workq threshold enables (0x1001 stores) */
    uint64_t pow_irq_latch; /* WQ_INT latches (acked via CVMX_POW_WQ_INT) */

    /* PKO command-buffer base (reassigned by the platform). */
    uint64_t pko_cmd_base;

    /* Guest command-queue state block and previous ring position. */
    uint64_t cmdq_state_phys;
    uint64_t pko_prev_base;
    uint64_t pko_prev_index;

    /* Host backend for the agl (guest eth/WAN) interface. */
    NICState *agl_nic;
    MemReentrancyGuard agl_reentrancy_guard;   /* zeroed (EE=off) */

    /* NCB DID-space windows. */
    MemoryRegion fpa_mr[FPA_POOLS];
    MemoryRegion pow_mr;
    MemoryRegion pko_mr;

    /* Workq15 -> CIU line, raised while a WQE is pending and armed. */
    qemu_irq pow_irq;
};

/* Assemble `size` big-endian bytes at p into a host integer. */
static uint64_t octeon_eth_be_ld(const uint8_t *p, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | p[i];
    }
    return v;
}

/* Store `size` bytes of v at p in big-endian order (byte 0 = MSB). */
static void octeon_eth_be_st(uint8_t *p, unsigned size, uint64_t v)
{
    for (unsigned i = 0; i < size; i++) {
        p[size - 1 - i] = (uint8_t)(v >> (8 * i));
    }
}

/* Apply the status-bit transforms for `offset` to the 64-bit word `w` read
 * from storage (see the header for which polls need which bits). */
static uint64_t octeon_eth_status(OcteonEthBlock *b, hwaddr offset,
                                  uint64_t w)
{
    if (!b->is_gmx0) {
        /* GMXX_PRTX_CFG(port) at 0x10 + port*0x800. */
        if (offset >= OCTEON_ETH_PRT_CFG_OFF &&
            (offset - OCTEON_ETH_PRT_CFG_OFF) % OCTEON_ETH_PRT_CFG_STRIDE == 0) {
            w |= OCTEON_ETH_PRT_CFG_IDLE;
        }
        return w;
    }

    /* GMX0 per-port registers at 0x1000 + port*0x400. */
    if (offset >= OCTEON_ETH_GMX0_PORT_OFF) {
        hwaddr rel = offset - OCTEON_ETH_GMX0_PORT_OFF;
        hwaddr port = rel / OCTEON_ETH_GMX0_PORT_STRIDE;
        hwaddr reg = rel % OCTEON_ETH_GMX0_PORT_STRIDE;
        if (port < OCTEON_ETH_GMX0_PORTS) {
            switch (reg) {
            case OCTEON_ETH_GMX0_CFG_OFF:
                /* bit15 is a self-clearing "init in progress" bit. */
                w &= ~OCTEON_ETH_GMX0_CFG_INIT;
                break;
            case OCTEON_ETH_GMX0_RX_INT_OFF:
                w |= OCTEON_ETH_GMX0_RX_INT_LINK;
                break;
            case OCTEON_ETH_GMX0_LINK_OFF:
                w |= OCTEON_ETH_GMX0_LINK_UP;
                break;
            default:
                break;
            }
        }
    }
    return w;
}

static uint64_t octeon_eth_read(void *opaque, hwaddr offset, unsigned size)
{
    OcteonEthBlock *b = opaque;

    if (size == 8) {
        /* All CSR reads from the kernel are 64-bit; inject the status bits at
         * the containing-word level. */
        return octeon_eth_status(b, offset,
                                 octeon_eth_be_ld(b->storage + (offset & ~7ULL),
                                                  8));
    }

    /* Sub-word access: extract the byte slice [offset, offset+size) from the
     * containing word after status injection, byte at `offset` as MSB. */
    uint64_t w = octeon_eth_status(b, offset,
                                   octeon_eth_be_ld(b->storage +
                                                    (offset & ~7ULL), 8));
    uint64_t v = 0;
    for (unsigned j = 0; j < size; j++) {
        int k = (offset & 7) + j;
        v = (v << 8) | ((w >> (8 * (7 - k))) & 0xff);
    }
    return v;
}

static void octeon_eth_write(void *opaque, hwaddr offset, uint64_t val,
                             unsigned size)
{
    OcteonEthBlock *b = opaque;
    octeon_eth_be_st(b->storage + offset, size, val);
}

static const MemoryRegionOps octeon_eth_ops = {
    .read = octeon_eth_read,
    .write = octeon_eth_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* AGL block: the kernel reads CVMX_AGL_PRTX_CTL(0) (offset 0x2000) and treats
 * .s.mode==0 as RGMII (1 port enabled); it also probes CVMX_AGL_GMX_BIST
 * (0x400) and polls CVMX_AGL_GMX_PRTX_CFG(0) (0x10).  The AGL GMX port
 * registers mirror the GMXX_PRTX_* layout, so reuse that block: writes are
 * stored and reads echo the stored value with rx_idle|tx_idle (bit12|13)
 * injected, matching what the kernel SGMII/AGL helpers poll for. */
static uint64_t octeon_eth_agl_read(void *opaque, hwaddr offset, unsigned size)
{
    return octeon_eth_read(opaque, offset, size);
}

static void octeon_eth_agl_write(void *opaque, hwaddr offset, uint64_t val,
                                 unsigned size)
{
    OcteonEthBlock *b = opaque;
    octeon_eth_be_st(b->storage + offset, size, val);
}

static const MemoryRegionOps octeon_eth_agl_ops = {
    .read = octeon_eth_agl_read,
    .write = octeon_eth_agl_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};

/* Kick QEMU's host backend to re-ask can_receive() now that pool capacity /
 * POW queue space has changed.  Real silicon's MAC constantly watches the RX
 * descriptor pool and queue, so a buffer return / POW slot free immediately
 * un-gates receive; QEMU, by contrast, only re-polls can_receive() when
 * something flushes its queued host packets.  Without this, a host frame that
 * arrived while pool0/pool1 was empty (or while the POW queue was full) sits
 * queued forever even after the guest drains, producing a permanent loss. */
static void oct_net_flush_queued(OcteonEthState *s)
{
    if (!s->agl_nic) { return; }
    NetClientState *q = qemu_get_queue(s->agl_nic);
    if (qemu_can_send_packet(q)) {
        qemu_flush_queued_packets(q);
    }
}

/* alloc: pop a buffer from the pool's free-list. */
static uint64_t oct_fpa_alloc(OctFpaPool *fp)
{
    if (fp->count == 0) { return 0; }
    uint64_t b = fp->slot[fp->ridx];
    fp->ridx = (fp->ridx + 1) % FPA_STACK_DEPTH;
    fp->count--;
    return b;
}

/* free: push a buffer (its physical address) back onto the pool. */
static void oct_fpa_free(OcteonEthState *s, OctFpaPool *fp, uint64_t phys)
{
    if (fp->count >= FPA_STACK_DEPTH) {
        /* Full-ring backstop; with FPA_STACK_DEPTH at 8192*8 never reached in
         * practice (hardware also rejects a free when no slot is free). */
        return;
    }
    fp->slot[fp->widx] = phys;
    fp->widx = (fp->widx + 1) % FPA_STACK_DEPTH;
    fp->count++;
    oct_net_flush_queued(s);
}

/* true when the pool has at least one buffer to hand out. */
static inline bool oct_fpa_pool_avail(OctFpaPool *fp)
{
    return fp->count > 0;
}

/* NCB DID-space read: cvmx_fpa1_alloc() does an 8-byte load at offset 0 of the
 * pool's DID base -> pop a buffer.  Reads at any other offset are ignored. */
static uint64_t oct_fpa_read(void *opaque, hwaddr off, unsigned size)
{
    OctFpaPool *fp = opaque;
    if (off == FPA_DID_CLK_COUNT) {
        /* CVMX_FPA_CLK_COUNT: CN7xxx DDR-clock measure uses this as
         * core_clocks.  Tick at the I/O rate from the SAME virtual clock as
         * IPD_CLK_COUNT so the two deltas stay ratio-consistent. */
        uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        return muldiv64(now, OCTEON_ETH_IO_HZ, NANOSECONDS_PER_SECOND);
    }
    if (off != 0) { return 0; }          /* alloc RING only reads slot 0 */
    return oct_fpa_alloc(fp);
}

/* NCB DID-space store: cvmx_fpa1_free() stores to [base | phys(buffer)]; the
 * region offset equals the buffer's physical address -> push it back. */
static void oct_fpa_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    OctFpaPool *fp = opaque;
    if (off == 0) { return; }            /* never free to the ring base itself */
    oct_fpa_free(fp->dev, fp, off);
}

static const MemoryRegionOps oct_fpa_ops = {
    .read = oct_fpa_read,
    .write = oct_fpa_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 8,
    .impl.max_access_size = 8,
};

/* Pool0 free-buffer counter synthesis: the guest refills pool0 when this read
 * is positive, so return the deficit vs the driver's target depth.  The pool's
 * true depth is fpa_pool[0].count, so the counter is derived from it (never
 * stored) and self-balances. */
static uint64_t oct_rx_refill_cnt(OcteonEthState *s)
{
    int deficit = OCT_POOL0_TARGET - (int)s->fpa_pool[0].count;
    return deficit < 0 ? 0 : (uint64_t)deficit;
}

/* DMA the frame for one doorbell and push it out to the host NIC. */
static void oct_pko_emit(OcteonEthState *s, int port, unsigned len,
                         uint8_t cw[32])
{
    /* cvmx_pko_command_word0_t (cvmx-hwpko.h, big-endian bitfields):
     * total_bytes = [15:0], segs = [21:16], gather = [31]. */
    uint64_t w0 = ldq_be_p(cw);
    uint16_t total_bytes = (uint16_t)(w0 & 0xffff);
    unsigned segs = (unsigned)((w0 >> 16) & 0x3f);
    bool gather = (w0 >> 31) & 1;
    /* cvmx_buf_ptr_t (word1: cw+8): size = [55:40], addr = low 40 bits. */
    uint64_t buf_addr = ldq_be_p(cw + 8) & 0xffffffffffULL;
    uint64_t ram_size = (uint64_t)memory_region_size(get_system_memory());
    uint8_t frame[2048];

    if (total_bytes == 0 || total_bytes > sizeof(frame)) {
        fprintf(stderr, "PKODY: drop frame on port %d: bad total_bytes=%u\n",
                port, total_bytes);
        return;
    }

    /* Transmit every PKO port to the single host NIC (agl data plane);
     * ports with no backend are dropped. */
    if (!s->agl_nic) {
        fprintf(stderr, "PKODY: no host NIC wired; drop port %d\n", port);
        return;
    }

    if (gather) {
        /* word1 addr points to a gather list of `segs` cvmx_buf_ptr_t entries
         * (8 bytes each), assembled by the driver into a pool1 buffer; each
         * entry names a fragment (addr,size) whose bytes concatenate to the
         * full frame of length total_bytes. */
        unsigned copy = 0;
        for (unsigned g = 0; g < segs && copy < total_bytes; g++) {
            uint8_t eb[8];
            if (buf_addr + (hwaddr)g * 8 + 8 > ram_size) {
                fprintf(stderr, "PKODY: drop gather port %d list 0x%llx out of "
                        "RAM\n", port, (unsigned long long)buf_addr);
                return;
            }
            physical_memory_read(buf_addr + (hwaddr)g * 8, eb, sizeof(eb));
            uint64_t e = ldq_be_p(eb);
            uint64_t eaddr = e & 0xffffffffffULL;
            unsigned esize = (unsigned)((e >> 40) & 0xffff);
            unsigned n = esize;
            if (n > total_bytes - copy) {
                n = total_bytes - copy;
            }
            if (!eaddr || eaddr + n > ram_size) {
                fprintf(stderr, "PKODY: drop gather port %d seg %u addr 0x%llx "
                        "size %u out of RAM\n",
                        port, g, (unsigned long long)eaddr, esize);
                return;
            }
            physical_memory_read(eaddr, frame + copy, n);
            copy += n;
        }
        if (copy != total_bytes) {
            fprintf(stderr, "PKODY: drop frame port %d: gather copy %u != "
                    "total %u\n", port, copy, total_bytes);
            return;
        }
    } else {
        /* Linear skb: whole frame is one buffer of length total_bytes. */
        if (!buf_addr || buf_addr + total_bytes > ram_size) {
            fprintf(stderr, "PKODY: drop frame on port %d: buf_addr 0x%llx "
                    "out of RAM\n", port, (unsigned long long)buf_addr);
            return;
        }
        physical_memory_read(buf_addr, frame, total_bytes);
    }
    {
        NetClientState *q = qemu_get_queue(s->agl_nic);
        if (!q || !q->peer) {
            fprintf(stderr, "PKOTX: NIC queue/peer missing; drop\n");
            return;
        }
        qemu_send_packet(q, frame, total_bytes);
    }
}

static bool oct_pow_full(OcteonEthState *s);
static void oct_pow_push(OcteonEthState *s, uint64_t wqe);
static void oct_pow_irq_update(OcteonEthState *s);

static void oct_pko_doorbell_write(void *opaque, hwaddr off,
                                   uint64_t val, unsigned size)
{
    OcteonEthState *s = opaque;
    unsigned queue = (uint32_t)((off >> 3) & 0x1ff);
    unsigned port  = (uint32_t)((off >> 12) & 0x1ff);
    unsigned len   = (unsigned)(val & 0x3);
    uint8_t cw[32] = { 0 };

    if (len < 2) { len = 2; }   /* doorbell value is 2 (QUEUE_HW) or 3 (QUEUE_WQE) */
    if (len > 3) { len = 3; }

    if (!s->pko_cmd_base) {
        return;
    }

    /* The driver already wrote len command words at base_paddr + index*8 of
     * the per-queue state slot (selected by the doorbell QUEUE field).  The
     * state block base is read at runtime from the guest global
     * __cvmx_cmd_queue_state_ptr (phys 0x854f80, XKSEG/CKSEG0 pointer) so the
     * model follows whatever block the guest actually initialized; fall back
     * to pko_cmd_base if unavailable. */
    {
        unsigned slot = PKO_CMDQ_INDEX(queue);
        uint8_t sd[16];
        if (!s->cmdq_state_phys) {
            uint8_t gbl[8];
            uint64_t spr = 0;
            physical_memory_read(OCT_CMDQ_STATE_PTR_PHYS, gbl, sizeof(gbl));
            spr = ldq_be_p(gbl);
            if (spr >= 0xffffffff80000000ULL) {
                s->cmdq_state_phys = spr - 0xffffffff80000000ULL;
            } else if (spr >= 0x8000000000000000ULL) {
                s->cmdq_state_phys = spr & 0xfffffffffffULL;
            }
            if (!s->cmdq_state_phys ||
                s->cmdq_state_phys == OCT_CMDQ_STATE_PTR_PHYS) {
                s->cmdq_state_phys = s->pko_cmd_base;
            }
        }
        physical_memory_read(s->cmdq_state_phys + PKO_CMDQ_STATE_OFF +
                             slot * 16, sd, sizeof(sd));
        /* Guest (old SDK) cvmx_cmd_queue qstate layout: word1 holds
         * fpa_pool[63:61] | (base_phys>>7)[60:28] | pool_size_m1[25:13] |
         * index[12:0]; word0 is always zero.  base_phys is the phys address of
         * the command buffer; the driver wrote the len newest command words at
         * base_phys + index*8. */
        uint64_t w1 = ldq_be_p(sd + 8);
        uint64_t base_paddr = ((w1 >> 28) & 0x1ffffffffULL) << 7;
        uint64_t index = w1 & 0x1fff;
        if (base_paddr == 0) {
            fprintf(stderr, "PKODY: port %d cmdq slot uninitialized "
                    "(base=0); drop\n", port);
            return;
        }
        /* In WQE mode (doorbell value 3) the driver additionally stores the
         * skb pointer at cmd word3 (offset 24) WITHOUT advancing the queue
         * index, so read it as part of the same window.  On a ring-full wrap
         * the driver reuses the ring: it writes the new command words at
         * ring[pool_size-3 .. pool_size-1], resets the slot index to 0, stores
         * phys(ring) as the new base, then rings the doorbell.  So the window
         * start is (index - len) modulo the ring size (pool_size_m1 + 1). */
        uint64_t pool_size_m1 = (w1 >> 13) & 0x1fff;
        unsigned ring_size = (unsigned)pool_size_m1 + 1;
        unsigned cmd_off = ((unsigned)index + ring_size - len) % ring_size;
        cmd_off *= 8;
        unsigned nread = len * 8;
        if (len == 3) { nread = 32; }   /* include word3 = skb pointer */
        /* Ring-full rebuild: the driver writes the len command words into the
         * CURRENT (about-to-be-abandoned) ring at old_base + old_index*8,
         * stores phys(new ring buffer) at word3, then resets the slot to
         * base=new_ring, index=0 and rings the doorbell.  The model reads the
         * slot AFTER that reset, so an index==0 window means the command words
         * are at the PREVIOUS doorbell's ring tail, NOT at base + (0 - len) mod
         * ring_size (the new ring is still empty).  Track the previous
         * (base, index) to locate them. */
        if (index == 0 && s->pko_prev_base) {
            physical_memory_read(s->pko_prev_base + s->pko_prev_index * 8,
                                 cw, nread);
            /* Ring-buffer recycle: on every ring-full rebuild the driver pops
             * a fresh FPA buffer as the next ring and never returns the
             * abandoned ring to the pool (no FPA free in the xmit path).  Real
             * silicon reports ring consumption through the PKO CMLD status;
             * the model does not emulate CMLD, so synthesize the recycle here
             * by pushing the abandoned ring back into its pool, else the
             * guest-side ring pool silently drains one buffer per rebuild. */
            unsigned ring_pool = (w1 >> 61) & 7;
            if (ring_pool < FPA_POOLS) {
                oct_fpa_free(s, &s->fpa_pool[ring_pool], s->pko_prev_base);
            }
        } else {
            physical_memory_read(base_paddr + cmd_off, cw, nread);
        }
        s->pko_prev_base = base_paddr;
        s->pko_prev_index = index;
    }
    oct_pko_emit(s, port, len, cw);

    /* TX-complete WQE return: doorbell value 3 == CVMX_PKO_QUEUE_WQE, so real
     * silicon DMA's a TX-complete WQE back into the POW work-queue after the
     * frame leaves the PKO.  The driver's NAPI poll tests word2.software
     * (bit 15): if set, it frees the skb (dev_kfree_skb_any, word3 holds the
     * skb pointer) and re-wakes the TX queue.  Without this WQE the guest
     * never releases TX skbs, the netdev TX queue stops once the stack's
     * outstanding-skb limit is hit, and every later packet is dropped ->
     * permanent 100% loss after a flood. */
    if (len == 3) {
        /* The skb pointer is NOT part of the queue entry.  The driver's
         * gather path FPA-allocates a staging buffer, stores the command
         * words there (word3 at +24 = skb), then writes the queue entry whose
         * word2 (cw+16) is a cvmx_buf_ptr pointing AT that staging buffer
         * (phys | 1<<40).  Follow it to recover the skb. */
        uint64_t w2 = ldq_be_p(cw + 16);
        uint64_t staging = w2 & 0xffffffffffULL;
        uint64_t skb = 0;
        if (staging && staging + 32 <=
                       (uint64_t)memory_region_size(get_system_memory())) {
            uint8_t sbuf[8];
            physical_memory_read(staging + 24, sbuf, sizeof(sbuf));
            skb = ldq_be_p(sbuf);
        }
        /* Return the TX-complete WQE only when the skb was recovered.  The
         * guest NAPI poll dereferences word3 (`ld s1,32(s4)`) as the skb: an
         * skb==0 WQE reads low physical memory, chains into a garbage pointer
         * fetch and dies with an unaligned ADE -> guest kernel crash.  So a
         * dropped/garbage command window must NOT emit a zero-skb WQE; the
         * TX-complete is simply withheld and the guest reclaims the skb on its
         * next xmit. */
        if (skb && !oct_pow_full(s)) {
            uint64_t wqe_phys = oct_fpa_alloc(&s->fpa_pool[0]);
            if (wqe_phys) {
                uint8_t wqe[128] = { 0 };
                /* word2.software (n64 ABI bitfield, LSB-first) marks this WQE
                 * as a TX-complete; word3 = the skb the driver must free. */
                stq_be_p(wqe + 0x10, 1ULL << 15);
                stq_be_p(wqe + 0x18, skb);
                physical_memory_write(wqe_phys, wqe, sizeof(wqe));
                oct_pow_push(s, wqe_phys);
                oct_pow_irq_update(s);
            }
        }
    }
}

static uint64_t oct_pko_doorbell_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static const MemoryRegionOps oct_pko_doorbell_ops = {
    .read = oct_pko_doorbell_read,
    .write = oct_pko_doorbell_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 8,
    .impl.max_access_size = 8,
};

static inline bool oct_pow_pending(OcteonEthState *s)
{
    return s->pow_rr != s->pow_ww;
}

/* True when the POW work-queue has no free slot for one more WQE (the ring
 * treats rr==ww as empty, so the maximum fill is POW_Q_DEPTH-1).  Hardware
 * faithful: once the RX queue fills, the incoming frame is dropped at the MAC
 * -- it is never handed a pool buffer (so no buffer is leaked by an overflow
 * drop) and the oldest pending work is NOT evicted. */
static inline bool oct_pow_full(OcteonEthState *s)
{
    return ((s->pow_ww + 1) % POW_Q_DEPTH) == s->pow_rr;
}

/* Re-evaluate the POW workq CIU line from the WQ_INT latch (set on a workq
 * threshold crossing while armed, cleared by the guest's CVMX_POW_WQ_INT ack
 * or by disarming WQ_INT_THRX).  The platform mirrors the level into CIU EN0
 * bit15 / pending0 bit15 and gates IP2 on (pending0 & en0), so the guest only
 * receives the interrupt after it enables the line. */
static void oct_pow_irq_update(OcteonEthState *s)
{
    uint64_t mask = (1ULL << POW_CIU_LINE);
    qemu_set_irq(s->pow_irq, (s->pow_irq_en & s->pow_irq_latch & mask) != 0);
}

static void oct_pow_push(OcteonEthState *s, uint64_t wqe)
{
    if (oct_pow_full(s)) {
        /* POW work-queue full -> drop the frame rather than evict oldest work.
         * Do NOT advance ww; the caller already returns on full/HIWATER, so
         * this is only an extra backstop. */
        return;
    }
    bool was_empty = !oct_pow_pending(s);
    uint64_t mask = (1ULL << POW_CIU_LINE);
    s->pow_wqe[s->pow_ww] = wqe;
    s->pow_ww = (s->pow_ww + 1) % POW_Q_DEPTH;
    /* A 0->1 count crossing with the workq armed latches WQ_INT (iq_thr=1). */
    if (was_empty && (s->pow_irq_en & mask)) {
        s->pow_irq_latch |= mask;
    }
    oct_pow_irq_update(s);
}

/* Pop the next pending WQE phys, or 0 if empty.  The WQ_INT latch (and hence
 * the CIU workq line) stays asserted until the guest acks CVMX_POW_WQ_INT --
 * the handler disarms WQ_INT_THRX and acks before polling, so the line drops
 * there and is not re-asserted by the guest's W1S. */
static uint64_t oct_pow_pop(OcteonEthState *s)
{
    if (!oct_pow_pending(s)) { return 0; }
    uint64_t w = s->pow_wqe[s->pow_rr];
    s->pow_rr = (s->pow_rr + 1) % POW_Q_DEPTH;
    oct_pow_irq_update(s);
    oct_net_flush_queued(s);
    return w;
}

/*
 * Host NIC (slirp/tap) -> guest RX.
 *
 * A frame is accepted whenever a data buffer and a WQE buffer exist (pool
 * availability), copied into the pool0 buffer and enqueued into the POW
 * work-queue; the guest NAPI poll drains it.  POW queue overflow is a
 * MAC-level drop: .receive() consumes the frame without allocating a buffer
 * and returns size, so no buffer is stranded and no QEMU net-core latch is
 * armed.
 *
 * .can_receive() MUST depend only on pool availability, never on the POW fill
 * level or on when the guest armed the POW WQ_INT threshold.  If it returned
 * false while POW was full, QEMU would append the frame to the NIC's
 * incoming_queue and tap_send() would disable the tap read handler; recovery
 * then relies on a queued-frame flush, which a transient guest->host tap
 * EAGAIN can block, orphaning the queue and leaving the tap read permanently
 * off -> host frames lost forever even after POW drains.
 *
 * .receive() copies the frame into a pool0 buffer at +128 (IPD_1st_mbuff_skip),
 * builds a 128-byte cvmx_wqe_t (word1: len/ipprt/grp=15, packet_ptr at +0x18
 * pointing at the data), deposits it into the POW work-queue and raises the
 * CIU workq line so the guest NAPI poll drains it.
 */
static bool octeon_net_can_receive(NetClientState *nc)
{
    /* Always report receive capacity so the host tap read handler stays armed.
     * If pool-empty gated can_receive() false, QEMU would close the tap read
     * (tap_send sees qemu_net_queue_send()==0 -> tap_read_poll(false)) and only
     * re-open it via a queued-frame flush (sent_cb), which cannot run while the
     * guest POW stays empty -> the tap would never be re-armed.  Frames that
     * cannot be queued (POW-full / pool-empty) are dropped at the MAC inside
     * .receive() returning size, so the tap stays open and delivery resumes as
     * soon as pool0/POW have room. */
    return true;
}

static ssize_t octeon_net_receive(NetClientState *nc,
                                  const uint8_t *buf, size_t size)
{
    /* The NAPI build_skb path reuses the FPA buffer as an sk_buff in place at
     * the buffer start, with the RX frame placed afterwards.  The frame must
     * live past the whole sk_buff struct (fields up to >= 0x100 are read by
     * the kernel: head@0x100, data@0x108), otherwise packet bytes overlap skb
     * fields such as dst@0x88 and __copy_skb_header's dst_hold() reads frame
     * bytes as a pointer -> unaligned AdEL.  Use a struct+pad area so a full
     * 1518-byte frame still fits in the 2048-byte FPA buffer. */
    /* True FPA modeling: buf_phys is the guest's own packet buffer that the
     * driver already created with __alloc_skb (cvm_oct_fill_hw_skbuff) and
     * pushed into pool0; the value oct_fpa_alloc returns here IS
     * phys(skb->data).  The skb struct, the s6 back-pointer at (data-8), and
     * head/data/tail are ALL already set up by the driver's fill; the emulator
     * must NOT fabricate or overwrite any of it -- its only job is to DMA the
     * received frame into the free buffer and hand the WQE over, exactly like
     * real hardware.  Releasing the skb later returns skb->head (a real slab
     * object) to kmem, which is what makes kfree/consume_skb legal. */
    OcteonEthState *s = qemu_get_nic_opaque(nc);
    enum { FPA_DATA_OFF = 0x80, FPA_DATA_MAX = FPA_BUF_SIZE - FPA_DATA_OFF };
    if (size == 0 || size > FPA_DATA_MAX) {
        /* Negative return would latch nc->receive_disabled and close the tap
         * read handler, so reject abnormally-sized frames outright. */
        return -1;
    }
    /* Hardware faithful: if the POW RX work-queue has no free slot, drop the
     * incoming frame at the MAC BEFORE touching the FPA pools.  Skipping the
     * alloc means no pool buffer is ever consumed for a frame that cannot be
     * queued, so a flood that out-runs the guest drain can never strand
     * pool0/pool1 buffers.  IMPORTANT: this drop MUST return size, not 0.  A 0
     * return makes QEMU's net core latch nc->receive_disabled and tap_send()
     * then disables the tap read handler, losing host frames forever even
     * after the guest drains POW.  Returning size models a MAC drop and keeps
     * the net core's queue empty and the tap read handler alive. */
    /* RX backpressure: drop at the MAC once the POW RX high-water is reached
     * (well before full), modelling a NIC descriptor-queue flow-control drop.
     * This bounds the recycled WQE set to within one guest NAPI poll budget. */
    unsigned pend = (s->pow_ww + POW_Q_DEPTH - s->pow_rr) % POW_Q_DEPTH;
    if (pend >= RX_HIWATER || oct_pow_full(s)) {
        return size;
    }

    uint64_t buf_phys = oct_fpa_alloc(&s->fpa_pool[0]);   /* = phys(skb->data) */
    uint64_t wqe_phys = oct_fpa_alloc(&s->fpa_pool[1]);   /* WQE (use first 128B) */
    if (!buf_phys || !wqe_phys) {
        if (buf_phys) { oct_fpa_free(s, &s->fpa_pool[0], buf_phys); }
        if (wqe_phys) { oct_fpa_free(s, &s->fpa_pool[1], wqe_phys); }
        /* MAC drop: report the frame as consumed so the net core never queues
         * it and keeps the tap read handler open. */
        return size;
    }

    /* DMA the received frame into the guest's free packet buffer (frame starts
     * at the buffer's data pointer, i.e. phys(head_area)+128 in the guest fill). */
    physical_memory_write(buf_phys, buf, size);

    /* Build the 128-byte WQE.  word1 (offset 8): len:16[63:48] ipprt:6[47:42]
     * qos:3[41:39] grp:4[38:35] tag_type:2[33:32] tag:32[31:0].  ipprt = IPD
     * port of agl.  On CN70xx/CN71xx (non-PKND), cvmx_helper_get_ipd_port()
     * hardcodes CVMX_HELPER_INTERFACE_MODE_AGL to 24.  grp must be the POW RX
     * group and tag_type = NULL (0). */
    uint8_t wqe[128] = { 0 };
    uint64_t ipprt = OCT_POW_IPD_AGL_PORT;
    /* The guest sets priv->rx_strip_fcs = 1 (cvm_oct_rgmii_start): the NAPI
     * poll strips 4 bytes from work->word1.len assuming the hardware appended
     * the Ethernet FCS.  slirp frames carry no FCS, so report len+4 so the
     * guest strip yields the original frame. */
    uint64_t word1 = ((uint64_t)(size + 4) << 48) | (ipprt << 42) |
                     ((uint64_t)OCTEON_ETH_POW_RX_GRP << 35);
    stq_be_p(wqe + 8, word1);
    /* word2 (offset 0x10), n64 ABI bitfields (LSB-first even on big-endian
     * MIPS): bufs=1 drives the in-place build_skb path: the pool0 data buffer
     * becomes the skb data and returns to kmem with it, so the guest's refill
     * (gated on the freebuf counter synthesized by oct_rx_refill_cnt) must
     * replenish pool0.  vlan_valid=1, vlan_id=1 model the common data path
     * where an external switch PVID-tags every frame (default VLAN 1) and the
     * GMX strips the tag on RX, leaving an untagged frame in the buffer while
     * the WQE still reports vlan_valid/vlan_id, so the driver maps VID 1 back
     * to eth and the kernel's vlan_untag_accel path is never entered. */
    uint64_t word2 = (1ULL << 9) | (1ULL << 56) | (1ULL << 47) | (1ULL << 32);
    stq_be_p(wqe + 0x10, word2);
    /* Preload the first 96 bytes of the frame into work->packet_data (WQE
     * offset 0x20).  The bufs=1 build_skb path consumes the buffer in place
     * and never reads this copy; the 96-byte cap keeps the stack WQE (128
     * bytes) from being overflowed. */
    size_t pdata = size < 96 ? size : 96;
    memcpy(wqe + 0x20, buf, pdata);
    /* packet_ptr (cvmx_buf_ptr, big-endian) at +0x18: i:1[63] back:4[62:59]
     * pool:3[58:56] size:16[55:40] addr:40[39:0].  Points straight at the
     * guest's buffer (phys(skb->data)); the driver's `ld s6,-8(s1)` reads the
     * s6 back-pointer the guest fill placed at (data-8), resolving skb = its
     * own __alloc_skb object. */
    uint64_t pptr = ((uint64_t)size << 40) | (buf_phys);
    stq_be_p(wqe + 0x18, pptr);
    physical_memory_write(wqe_phys, wqe, sizeof(wqe));

    oct_pow_push(s, wqe_phys);
    /* The POW WQ_INT line is gated by the guest's threshold enable
     * (oct_pow_write tracks it in pow_irq_en): on real silicon a workq only
     * raises WQ_INT after cvm_oct writes POW_WQ_INT_THR.  If the guest never
     * armed the line, only the polling get-work path (oct_pow_read / ioBDMA
     * scratch) can pick the packet up. */
    oct_pow_irq_update(s);
    return size;
}

static void octeon_net_link_status_changed(NetClientState *nc)
{
    /* No explicit link state is reported to the guest; the GMX/AGL CSR model
     * already fakes "link up". */
}

static NetClientInfo octeon_net_info = {
    .type    = NET_CLIENT_DRIVER_NIC,
    .size    = sizeof(NICState),
    .can_receive         = octeon_net_can_receive,
    .receive             = octeon_net_receive,
    .link_status_changed = octeon_net_link_status_changed,
};

static uint64_t oct_pow_read(void *opaque, hwaddr off, unsigned size)
{
    OcteonEthState *s = opaque;
    /* CVMX_POW_BIST_STAT: u-boot/CFE boot BIST reads this via
     * cvmx_read_csr() and masks it with make_cm_mask(cm,16) (CN61xx:
     * 0xf<<16); any set bit is reported as "BIST FAILURE".  Must return 0
     * (BIST passed), NOT the no_work response, or the firmware reports
     * "BIST FAILURE: POW_BIST_STAT ... 0x8000000000000001". */
    if ((uint64_t)POW_DID_BASE + (uint64_t)off == OCT_POW_BIST_STAT_PHYS) {
        return 0;
    }

    uint64_t resp = 0x8000000000000001ULL;   /* no_work: bit63+bit0 set */

    /* Only the real get-work read may drain the RX queue.  The kernel's inlined
     * cvmx_pow_work_request_sync inserts the POW group into [36:39] of the DID
     * offset, producing off = 0xf0000000000 + {0,4,8} for the sync get-work
     * load this driver decodes with `bltz v0`.  EVERY other read into the POW
     * XKPHYS window is a separate CSR, most notably the cvm_oct_napi_poll_38
     * RMW `ld v1,0(v0)` at off=0x70000000000 (PIN 0x1670000000000): that
     * result is dins'ed + OR'd with a bitmask and written back, it is NOT
     * decoded as a WQE.  If we pop on that unrelated read, the queue drains
     * here and the real get-work finds the queue empty and reports no_work ->
     * the poll never reaches its work-processing point.  So gate the pop on
     * the get-work group: get-work has the high nibble 0xf (off =
     * 0xf0000000000+{0,4,8}), while the RMW CSR above has 0x7. */
    bool is_getwork = (((uint64_t)off >> 40) & 0xff) == 0xf;

    /* The kernel's inlined cvmx_pow_work_request_sync decodes the response by
     * sign bit: it does `bltz v0` (bit63) and treats the load as "no work"
     * only when bit63 is SET.  If bit63 is clear it ORs the low bits with
     * 0x80000.. and treats it as a valid WQE pointer, dereferencing garbage
     * (ADE).  So the no_work response MUST set bit63 (not just bit0). */
    if (is_getwork && oct_pow_pending(s)) {
        uint64_t wqe = oct_pow_pop(s);
        if (wqe) {
            /* s_work response: grp in [57:48], WQE phys in the low 42 bits,
             * bit63 clear so the sign-bit decoder treats it as valid work. */
            resp = ((uint64_t)OCTEON_ETH_POW_RX_GRP << 48) | wqe;
        }
    }
    return resp;
}

static void oct_pow_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    OcteonEthState *s = opaque;
    uint64_t pin = (uint64_t)POW_DID_BASE + (uint64_t)off;
    /* Workq interrupt enable/clear.  Two address families, both carrying a
     * per-workq THR enable at base + irq*8 with bit0 = enable:
     *  - legacy CN6xxx: PIN 0x1670000000080 + irq*8 (off 0x70000000080).
     *  - CN7x (cvm_oct_no_more_work, PRID 0xd91): PIN 0x1670000007000 +
     *    (pow_receive_group << 3) (off 0x70000007000 family), val=0x4001.
     * octeon_pow_open writes 0x1001 to enable a workq, cvm_oct_do_interrupt
     * writes 0 to clear it.  These gate the CIU workq line. */
    if ((pin >= 0x1670000000080ULL && pin < 0x1670000000100ULL) ||
        (pin >= 0x1670000007000ULL && pin < 0x1670000007100ULL)) {
        uint64_t base = (pin >= 0x1670000007000ULL)
                      ? 0x1670000007000ULL : 0x1670000000080ULL;
        unsigned irq = (unsigned)((pin - base) >> 3);
        if (irq < 16) {
            uint64_t imask = (1ULL << irq);
            if (val & 1) {
                s->pow_irq_en |= imask;
                /* Re-arming while the workq is already non-empty re-crosses
                 * the threshold: re-latch WQ_INT (covers work that arrived
                 * while the handler had the threshold disabled). */
                if (oct_pow_pending(s)) {
                    s->pow_irq_latch |= imask;
                }
            } else {
                s->pow_irq_en &= ~imask;
                s->pow_irq_latch &= ~imask;   /* disarmed: no interrupt source */
            }
            oct_pow_irq_update(s);
        }
    } else if (pin == 0x1670000000200ULL) {
        /* CVMX_POW_WQ_INT: write-1 ack, clears the matching workq WQ_INT
         * latches.  cvm_oct_do_interrupt writes 1<<pow_receive_group here
         * right after disarming WQ_INT_THRX; clearing the latch here is what
         * stops the CIU workq line from instantly re-firing on the guest's
         * subsequent CIU EN0 W1S. */
        s->pow_irq_latch &= ~val;
        oct_pow_irq_update(s);
    }
    /* All other POW stores (tag-switch, deschedule, acks at 0x1000/...) are
     * no-ops (nowhere to store). */
}

static const MemoryRegionOps oct_pow_ops = {
    .read = oct_pow_read,
    .write = oct_pow_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 8,
    .impl.max_access_size = 8,
};

static void octeon_eth_realize(DeviceState *dev, Error **errp)
{
    OcteonEthState *s = OCTEON_ETH(dev);
    Object *obj = OBJECT(dev);

    /* GMX / AGL CSR windows, grouped in one container at their absolute MIO
     * offsets.  The platform maps the container at MIO offset 0 (priority 1). */
    memory_region_init(&s->mio, obj, "octeon-eth-mio", OCTEON_ETH_MIO_SIZE);

    s->gmx_prt.storage = g_new0(uint8_t, OCTEON_ETH_GMX_PRT_SIZE);
    s->gmx_prt.is_gmx0 = false;
    memory_region_init_io(&s->gmx_prt_mr, obj, &octeon_eth_ops, &s->gmx_prt,
                          "octeon.gmx_prt", OCTEON_ETH_GMX_PRT_SIZE);
    memory_region_add_subregion_overlap(&s->mio, OCTEON_ETH_GMX_PRT_OFF,
                                        &s->gmx_prt_mr, 1);

    s->gmx0.storage = g_new0(uint8_t, OCTEON_ETH_GMX0_SIZE);
    s->gmx0.is_gmx0 = true;
    memory_region_init_io(&s->gmx0_mr, obj, &octeon_eth_ops, &s->gmx0,
                          "octeon.gmx0", OCTEON_ETH_GMX0_SIZE);
    memory_region_add_subregion_overlap(&s->mio, OCTEON_ETH_GMX0_OFF,
                                        &s->gmx0_mr, 1);

    s->agl.storage = g_new0(uint8_t, OCTEON_ETH_AGL_SIZE);
    s->agl.is_gmx0 = false;
    memory_region_init_io(&s->agl_mr, obj, &octeon_eth_agl_ops, &s->agl,
                          "octeon.agl", OCTEON_ETH_AGL_SIZE);
    memory_region_add_subregion_overlap(&s->mio, OCTEON_ETH_AGL_OFF,
                                        &s->agl_mr, 1);

    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->pow_irq);

    /* FPA1 NCB DID-space windows: one 256MB window per pool, base =
     * CVMX_ADDR_DID(FPA,pool) = 0x8001280000000000 + (pool << 40).  A read at
     * offset 0 is cvmx_fpa_alloc() (pop a pre-filled buffer); a store at
     * offset = buffer's phys is cvmx_fpa_free() (push it back).  These are
     * system-wide DID regions, independent of the per-port MIO window; the
     * priority is arbitrary, chosen high enough to win any platform overlap. */
    for (int p = 0; p < FPA_POOLS; p++) {
        uint64_t base = FPA_DID_BASE + ((uint64_t)p << 40);
        s->fpa_pool[p].dev = s;
        memory_region_init_io(&s->fpa_mr[p], obj, &oct_fpa_ops,
                              &s->fpa_pool[p], "octeon.fpa", FPA_DID_WINDOW);
        memory_region_add_subregion_overlap(get_system_memory(), base,
                                            &s->fpa_mr[p], 0);
    }

    /* POW get-work DID (cvmx_pow_work_request_sync, DID TAG_SWTAG=0x60):
     * answer "no_work" so the NAPI poll returns an empty queue gracefully
     * instead of dereferencing garbage on the unmodeled DID (ADE fix). */
    memory_region_init_io(&s->pow_mr, obj, &oct_pow_ops, s, "octeon.pow",
                          POW_DID_WINDOW);
    memory_region_add_subregion_overlap(get_system_memory(), POW_DID_BASE,
                                        &s->pow_mr, 0);

    /* PKO doorbell DID (cvmx_pko_doorbell, DID PKT_SEND=0x52): the guest AGL
     * xmit path stores the command-word count here to trigger a frame DMA; the
     * doorbell engine reads the command words from pko_cmd_base and sends the
     * frame out through the agl host NIC. */
    memory_region_init_io(&s->pko_mr, obj, &oct_pko_doorbell_ops, s,
                          "octeon.pko-doorbell", PKO_DID_WINDOW);
    memory_region_add_subregion_overlap(get_system_memory(), PKO_DID_BASE,
                                        &s->pko_mr, 0);

    /* Host NIC for the AGL data plane: bind the model "octeon-agl" to agl.
     * Configure with e.g.
     *   -nic user,model=octeon-agl,net=10.0.2.0/24,hostfwd=tcp::2323-10.0.2.15:23
     * Guest TX from port 0 leaves via this NIC; host->guest RX enters via its
     * .receive callback (which feeds the POW work-queue -> CIU line 15). */
    {
        NICInfo *nd = qemu_find_nic_info("octeon-agl", false, NULL);
        if (nd) {
            NICConf *conf = g_new0(NICConf, 1);
            conf->macaddr = nd->macaddr;
            conf->peers.queues = 1;
            conf->peers.ncs[0] = nd->netdev;
            s->agl_nic = qemu_new_nic(&octeon_net_info, conf, "octeon-agl",
                                      "octeon-agl", &s->agl_reentrancy_guard,
                                      s);
            info_report("Octeon: AGL host NIC agl wired to \"%s\" (%s)",
                        nd->model ? nd->model : "(default)",
                        nd->netdev ? nd->netdev->name : "?");
        } else {
            info_report("Octeon: no -nic model=octeon-agl; agl has no host "
                        "backend (packets to/from the guest are dropped)");
        }
    }
}

static void octeon_eth_instance_finalize(Object *obj)
{
    OcteonEthState *s = OCTEON_ETH(obj);
    if (s->agl_nic) {
        qemu_del_nic(s->agl_nic);
    }
    g_free(s->gmx_prt.storage);
    g_free(s->gmx0.storage);
    g_free(s->agl.storage);
}

static void octeon_eth_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = octeon_eth_realize;
    /* Created by the platform (octeon_eth_init), not user-creatable. */
    dc->user_creatable = false;
}

static const TypeInfo octeon_eth_info = {
    .name = TYPE_OCTEON_ETH,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(OcteonEthState),
    .instance_finalize = octeon_eth_instance_finalize,
    .class_init = octeon_eth_class_init,
};

static void octeon_eth_register_types(void)
{
    type_register_static(&octeon_eth_info);
}

type_init(octeon_eth_register_types)

/* Instantiate the device and map its MIO container at offset 0 of the
 * platform MIO window (priority 1).  @mio == NULL skips the GMX/AGL windows
 * but keeps the DID data plane. */
OcteonEthState *octeon_eth_init(MemoryRegion *mio)
{
    OcteonEthState *s = OCTEON_ETH(qdev_new(TYPE_OCTEON_ETH));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(s), &error_fatal);
    if (mio) {
        MemoryRegion *mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(s), 0);
        memory_region_add_subregion_overlap(mio, 0, mr, 1);
    }
    return s;
}

bool octeon_eth_pow_pending(OcteonEthState *s)
{
    return s && s->pow_rr != s->pow_ww;
}

uint64_t octeon_eth_pow_pop(OcteonEthState *s)
{
    return s ? oct_pow_pop(s) : 0;
}

uint64_t octeon_eth_rx_refill_cnt(OcteonEthState *s)
{
    return s ? oct_rx_refill_cnt(s) : 0;
}

void octeon_eth_set_pko_cmd_base(OcteonEthState *s, hwaddr base)
{
    if (s) {
        s->pko_cmd_base = base;
    }
}
