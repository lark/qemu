/*
 * oct_memcov.c - top-down MMIO coverage audit for Octeon
 *
 * Keeps only accesses that resolve to a device register
 * (qemu_plugin_hwaddr_is_io()) and aggregates read/write counts, access width
 * and sample PCs per physical address.  Regions not covered by the `modeled=`
 * list are printed as [UNCLAIMED], exposing modeling gaps.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <glib.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

/* per-insn payload so the mem callback can report the owning PC */
typedef struct {
    uint64_t vaddr;
} InsnInfo;

typedef struct {
    uint64_t phys;
    uint64_t rcount, wcount;
    unsigned size;
    uint64_t pc[4];      /* a few sample PCs (mix of R and W sites) */
    unsigned npc;
} AddrRec;

static GHashTable *hits;        /* phys -> AddrRec* */
static bool silent;
static int max_rec;             /* hard cap on distinct addresses (defense) */

/* catch-all "claimed" device windows (base..base+size-1) */
typedef struct {
    uint64_t base, size;
} Claimed;
static Claimed *claimed;
static unsigned claimed_n;

static bool covered(uint64_t phys)
{
    for (unsigned i = 0; i < claimed_n; i++) {
        if (phys >= claimed[i].base && phys < claimed[i].base + claimed[i].size) {
            return true;
        }
    }
    return false;
}

static void mem_cb(unsigned vcpu_index, qemu_plugin_meminfo_t info,
                   uint64_t vaddr, void *udata)
{
    InsnInfo *ii = udata;
    struct qemu_plugin_hwaddr *hw = qemu_plugin_get_hwaddr(info, vaddr);
    if (!hw) {
        return;                       /* hwaddr unavailable: skip */
    }
    /* Classify device registers by physical address: qemu_plugin_hwaddr_is_io()
     * is not reliable for MMIO in this QEMU. */
    uint64_t phys = qemu_plugin_hwaddr_phys_addr(hw);
    /* Octeon device registers live at or above 4 GiB; code/data/SRAM/DDR
     * sit below.  Ignore low addresses to keep the report register-only. */
    if (phys < 0x100000000ULL) {
        return;
    }
    bool is_store = qemu_plugin_mem_is_store(info);

    AddrRec *r = g_hash_table_lookup(hits, &phys);
    if (!r) {
        if (max_rec > 0 && g_hash_table_size(hits) >= max_rec) {
            return;                   /* cap hit: drop new addresses */
        }
        r = g_new0(AddrRec, 1);
        r->phys = phys;
        r->size = 8U << qemu_plugin_mem_size_shift(info);
        g_hash_table_insert(hits, &r->phys, r);
    }
    if (is_store) {
        r->wcount++;
    } else {
        r->rcount++;
    }
    if (r->npc < 4) {
        uint64_t pc = ii ? ii->vaddr : 0;
        /* avoid spamming the same PC (a hot poll) */
        for (unsigned k = 0; k < r->npc; k++) {
            if (r->pc[k] == pc) {
                goto done;
            }
        }
        r->pc[r->npc++] = pc;
    }
done:;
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
    const AddrRec *ra = *(const AddrRec **)a;
    const AddrRec *rb = *(const AddrRec **)b;
    return (ra->phys > rb->phys) - (ra->phys < rb->phys);
}

static void print_all(void)
{
    guint n = g_hash_table_size(hits);
    AddrRec **arr = g_new0(AddrRec *, n + 1);
    GHashTableIter it;
    gpointer k, v;
    guint idx = 0;
    g_hash_table_iter_init(&it, hits);
    while (g_hash_table_iter_next(&it, &k, &v)) {
        arr[idx++] = v;
    }
    qsort(arr, idx, sizeof(AddrRec *), cmp_rec);

    uint64_t rsum = 0, wsum = 0, nunc = 0;
    GString *s = g_string_new(NULL);
    g_string_printf(s, "oct_memcov: %u distinct device addresses touched\n", n);
    qemu_plugin_outs(s->str);
    g_string_erase(s, 0, -1);

    for (guint i = 0; i < idx; i++) {
        AddrRec *r = arr[i];
        bool has_r = r->rcount > 0, has_w = r->wcount > 0;
        bool unc = !covered(r->phys);
        if (unc) {
            nunc++;
        }
        g_string_printf(s, "%s phys=0x%016"PRIx64" %c%c size=%u "
                        "R=%"PRIu64" W=%"PRIu64" pc=%#.0"PRIx64"\n",
                        unc ? "[UNCLAIMED]" : "           ",
                        r->phys, has_r ? 'r' : '-', has_w ? 'w' : '-',
                        r->size, r->rcount, r->wcount,
                        r->npc ? r->pc[0] : 0);
        qemu_plugin_outs(s->str);
        rsum += r->rcount;
        wsum += r->wcount;
    }
    if (!silent) {
        g_string_printf(s, "oct_memcov: total R=%"PRIu64" W=%"PRIu64
                        " accesses over %u addresses; %"PRIu64" unclaimed\n",
                        rsum, wsum, n, nunc);
        qemu_plugin_outs(s->str);
    }
    g_string_free(s, true);
    g_free(arr);
}

static void plugin_exit(void *p)
{
    print_all();
    g_hash_table_destroy(hits);
}

static bool parse_claimed(const char *arg)
{
    /* comma/space separated entries "base:size" */
    gchar **entries = g_strsplit_set(arg, ", ", -1);
    for (gchar **e = entries; *e; e++) {
        if ((*e)[0] == '\0') {
            continue;
        }
        char *colon = strchr(*e, ':');
        if (!colon) {
            g_strfreev(entries);
            return false;
        }
        *colon = '\0';
        uint64_t base = g_ascii_strtoull(*e, NULL, 0);
        uint64_t size = g_ascii_strtoull(colon + 1, NULL, 0);
        if (size == 0) {
            g_strfreev(entries);
            return false;
        }
        claimed = g_renew(Claimed, claimed, claimed_n + 1);
        claimed[claimed_n].base = base;
        claimed[claimed_n].size = size;
        claimed_n++;
    }
    g_strfreev(entries);
    return true;
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info,
                                           int argc, char **argv)
{
    for (int i = 0; i < argc; i++) {
        char *eq = strchr(argv[i], '=');
        if (eq) {
            g_auto(GStrv) kv = g_strsplit(argv[i], "=", 2);
            if (g_strcmp0(kv[0], "modeled") == 0 && kv[1]) {
                if (!parse_claimed(kv[1])) {
                    fprintf(stderr, "oct_memcov: bad modeled list\n");
                    return -1;
                }
            } else if (g_strcmp0(kv[0], "silent") == 0) {
                silent = true;
            } else if (g_strcmp0(kv[0], "max") == 0 && kv[1]) {
                max_rec = (int)g_ascii_strtoull(kv[1], NULL, 0);
            }
        } else if (strchr(argv[i], ':')) {
            /* QEMU splits -plugin args on commas, so the trailing entries of a
             * "base:size,base:size,..." modeled list arrive here without "=". */
            if (!parse_claimed(argv[i])) {
                fprintf(stderr, "oct_memcov: bad modeled entry %s\n", argv[i]);
                return -1;
            }
        }
    }
    hits = g_hash_table_new(g_int64_hash, g_int64_equal);
    qemu_plugin_register_vcpu_tb_trans_cb(id, vcpu_tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, plugin_exit, NULL);
    return 0;
}