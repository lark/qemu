/*
 * arb_urm.c - Arbator unwritten-read monitor (URM) plugin.
 *
 * Flags guest data reads of RAM units never written, neither by the guest nor
 * by the model's staging writes, attributing each hit to the guest PC and
 * virtual address.  A vcpu_mem callback consults the written-bitmap published
 * by the arbator URM module (qemu_plugin_arb_urm_get_info()): stores set the
 * bit, loads of units still unset are logged.  Code fetch is not monitored.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <glib.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <qemu-plugin.h>
#include <qemu-plugin-urm.h>

/* URM is an optional debug feature; allow loading against QEMU builds
 * without it instead of failing the dynamic loader. */
#if defined(__GNUC__)
#pragma weak qemu_plugin_arb_urm_get_info
#endif

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

/* per-insn payload: the owning instruction's virtual address */
typedef struct {
    uint64_t vaddr;
} InsnInfo;

/* ---- shared bitmap (published by hw/arbator/urm/arbator-urm.c) ---- */
static ArbatorUrmInfo urm;
static bool urm_ready;

static void urm_lazy_init(void)
{
    if (urm_ready) {
        return;
    }
#if defined(__GNUC__)
    if (!qemu_plugin_arb_urm_get_info) {
        return;
    }
#endif
    if (!qemu_plugin_arb_urm_get_info(&urm)) {
        return;
    }
    if (urm.header->magic != ARBATOR_URM_MAGIC ||
        urm.header->version != ARBATOR_URM_VERSION) {
        return;
    }
    urm_ready = true;
}

static inline unsigned granule_shift(uint32_t granule)
{
    unsigned shift = 0;

    while ((1u << shift) < granule) {
        shift++;
    }
    return shift;
}

static bool in_any_region(uint64_t pa)
{
    for (uint32_t i = 0; i < urm.header->region_count; i++) {
        const ArbatorUrmRegionDesc *r = &urm.regions[i];

        if (pa >= r->base && pa - r->base < r->size) {
            return true;
        }
    }
    return false;
}

/* A unit counts as written when at least one window covering it has the bit
 * (overlapping windows with independent maps). */
static bool unit_written(uint64_t pa)
{
    bool written = false;

    for (uint32_t i = 0; i < urm.header->region_count; i++) {
        const ArbatorUrmRegionDesc *r = &urm.regions[i];
        uint64_t u;

        if (pa < r->base || pa - r->base >= r->size) {
            continue;
        }
        u = (pa - r->base) >> granule_shift(r->granule);
        written |= !!(urm.bitmap[r->map_off + (u >> 3)] & (1u << (u & 7)));
    }
    return written;
}

static void mark_range(uint64_t pa, unsigned size)
{
    for (uint32_t i = 0; i < urm.header->region_count; i++) {
        const ArbatorUrmRegionDesc *r = &urm.regions[i];
        uint64_t lo = MAX(pa, r->base);
        uint64_t hi = MIN(pa + size, r->base + r->size);
        uint64_t u, uend;

        if (lo >= hi) {
            continue;
        }
        u = (lo - r->base) >> granule_shift(r->granule);
        uend = ((hi - r->base) + r->granule - 1) >> granule_shift(r->granule);
        for (; u < uend; u++) {
            ((uint8_t *)urm.bitmap)[r->map_off + (u >> 3)] |=
                (uint8_t)(1u << (u & 7));
        }
    }
}

/* ---- per-unit unwritten-read log (bounded) ---- */
typedef struct {
    uint64_t pa;      /* phys of the unit */
    uint64_t pc;      /* first reader */
    uint64_t va;      /* virtual address of the first read */
    uint64_t value;   /* value the first read returned (host-endian) */
    uint64_t count;   /* how many times this unit was read unwritten */
    unsigned size;    /* access width of the first read */
} UnwrittenRec;

static GHashTable *unwritten;   /* unit (u64 pa) -> UnwrittenRec* */
static uint64_t n_printed;      /* first-occurrence lines emitted */
static uint64_t read_total, store_total, io_skip, other_skip;
#define URM_PRINT_MAX   4096
#define URM_REC_MAX     131072

static void urm_log_unwritten(uint64_t pa, uint64_t va, uint64_t pc,
                              unsigned size, qemu_plugin_meminfo_t minfo)
{
    UnwrittenRec *r = g_hash_table_lookup(unwritten, &pa);

    if (!r) {
        if (g_hash_table_size(unwritten) >= URM_REC_MAX) {
            return;   /* cap hit: stop tracking new units */
        }
        r = g_new0(UnwrittenRec, 1);
        r->pa = pa;
        r->pc = pc;
        r->va = va;
        r->value = qemu_plugin_mem_get_value(minfo).data.u64;
        r->size = size;
        r->count = 1;
        g_hash_table_insert(unwritten, &r->pa, r);
        if (n_printed < URM_PRINT_MAX) {
            n_printed++;
            fprintf(stderr,
                    "URM-UNWRITTEN pa=%#08"PRIx64" va=%#016"PRIx64
                    " pc=%#016"PRIx64" size=%u value=%#"PRIx64"\n",
                    pa, va, pc, size, r->value);
        }
    } else {
        r->count++;
    }
}

static void mem_cb(unsigned vcpu_index, qemu_plugin_meminfo_t minfo,
                   uint64_t vaddr, void *udata)
{
    InsnInfo *ii = udata;
    uint64_t pc = ii ? ii->vaddr : 0;
    struct qemu_plugin_hwaddr *hw;
    uint64_t pa;
    unsigned size;

    if (!urm_ready) {
        urm_lazy_init();
        if (!urm_ready) {
            return;   /* bitmap not published yet */
        }
    }
    hw = qemu_plugin_get_hwaddr(minfo, vaddr);
    if (!hw) {
        other_skip++;
        return;
    }
    pa = qemu_plugin_hwaddr_phys_addr(hw);
    if (!in_any_region(pa)) {
        io_skip++;
        return;
    }

    size = 1U << qemu_plugin_mem_size_shift(minfo);
    if (qemu_plugin_mem_is_store(minfo)) {
        store_total++;
        mark_range(pa, size);
        return;
    }

    read_total++;
    for (uint32_t i = 0; i < urm.header->region_count; i++) {
        const ArbatorUrmRegionDesc *r = &urm.regions[i];
        uint64_t u, ulast;

        if (pa < r->base || pa - r->base >= r->size) {
            continue;
        }
        u = (pa - r->base) >> granule_shift(r->granule);
        ulast = (pa + size - 1 - r->base) >> granule_shift(r->granule);
        for (; u <= ulast; u++) {
            uint64_t unit = r->base + (u << granule_shift(r->granule));

            if (!unit_written(unit)) {
                urm_log_unwritten(unit, vaddr, pc, size, minfo);
                return;   /* one line per access, not per spanned unit */
            }
        }
    }
}

static void vcpu_tb_trans(struct qemu_plugin_tb *tb, void *userdata)
{
    size_t n = qemu_plugin_tb_n_insns(tb);

    for (size_t i = 0; i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        InsnInfo *ii = g_new0(InsnInfo, 1);

        ii->vaddr = qemu_plugin_insn_vaddr(insn);
        qemu_plugin_register_vcpu_mem_cb(insn, mem_cb, QEMU_PLUGIN_CB_NO_REGS,
                                         QEMU_PLUGIN_MEM_RW, ii);
    }
}

static int cmp_rec(const void *a, const void *b)
{
    const UnwrittenRec *ra = *(const UnwrittenRec **)a;
    const UnwrittenRec *rb = *(const UnwrittenRec **)b;

    if (ra->count != rb->count) {
        return (ra->count < rb->count) - (ra->count > rb->count);
    }
    return (ra->pa > rb->pa) - (ra->pa < rb->pa);
}

static void plugin_exit(void *p)
{
    fprintf(stderr, "URM-SUMMARY reads=%"PRIu64" stores=%"PRIu64
            " io/other-skipped=%"PRIu64"+%"PRIu64
            " unwritten-units=%u printed=%"PRIu64"\n",
            read_total, store_total, io_skip, other_skip,
            g_hash_table_size(unwritten), n_printed);

    guint n = g_hash_table_size(unwritten);
    UnwrittenRec **arr = g_new0(UnwrittenRec *, n + 1);
    GHashTableIter it;
    gpointer k, v;
    guint idx = 0;

    g_hash_table_iter_init(&it, unwritten);
    while (g_hash_table_iter_next(&it, &k, &v)) {
        arr[idx++] = v;
    }
    qsort(arr, idx, sizeof(UnwrittenRec *), cmp_rec);

    /* Top unwritten-read units (most-read first). */
    guint show = idx < 200 ? idx : 200;
    for (guint i = 0; i < show; i++) {
        UnwrittenRec *r = arr[idx - 1 - i];
        fprintf(stderr, "URM-TOP count=%"PRIu64" pa=%#08"PRIx64
                " va=%#016"PRIx64" pc=%#016"PRIx64" size=%u value=%#"PRIx64"\n",
                r->count, r->pa, r->va, r->pc, r->size, r->value);
    }
    g_free(arr);
    g_hash_table_destroy(unwritten);
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info,
                                           int argc, char **argv)
{
    unwritten = g_hash_table_new(g_int64_hash, g_int64_equal);
    urm_lazy_init();   /* usually not ready yet (machine init comes later) */
    qemu_plugin_register_vcpu_tb_trans_cb(id, vcpu_tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, plugin_exit, NULL);
    return 0;
}
