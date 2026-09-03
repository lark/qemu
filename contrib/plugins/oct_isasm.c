/*
 * oct_isasm.c - event-gated instruction trace + data snapshot for Octeon
 *
 * Three primitives, all driven by rules from a plain-line config file: a
 * persistent in_asm stream bounded by begin/end events, a hit-capped hexdump of
 * a guest region, and timestamped report markers.  Events match an exact
 * address, an address range, an opcode/mask or a physical memory access.
 * MIPS has no plugins register interface, so CPU state comes from TCG probes.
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

typedef enum { EV_ADDR, EV_ARANGE, EV_INSN, EV_MEM } EvKind;
typedef struct {
    EvKind kind;
    uint64_t a;
    uint64_t b;
    enum qemu_plugin_mem_rw rw;
} Event;

typedef enum { GT_BEGIN, GT_END, GT_REPORT, GT_DUMP } RuleKind;
typedef struct {
    RuleKind kind;
    Event ev;
    uint64_t dump_addr;
    size_t dump_len;
    uint64_t dump_max;
    uint64_t dump_hits;
    bool latched;                 /* one-shot: suppress re-BEGIN after a width close */
} Rule;

/* per-insn payload attached to the universal exec callback */
typedef struct {
    uint64_t vaddr;
    uint32_t op;
    char *disas;
} InsnInfo;

static GPtrArray *rules;              /* Rule* */

static bool has_begin;                /* any BEGIN rule -> run universal exec cb */
static bool need_universal;           /* has_begin || any non-MEM rule */
static bool has_mem_rule;
static enum qemu_plugin_mem_rw mem_rw;

static int64_t width = -1;            /* stream line cap after begin, -1 = off */
static bool stream_active;
static int64_t stream_remaining;
static Rule *open_rule;               /* BEGIN rule that currently owns the stream */

static gint64 t0;                     /* plugin start, monotonic us */
static bool header_done;

/* rawout=<path>: when a GT_DUMP rule fires, ALSO write the byte-for-byte
 * contents of its [dump_addr, dump_addr+dump_len) region to <path>.  Useful
 * for snapshotting guest RAM to disk when the guest holds the BQL in a tight
 * TCG loop and the HMP "pmemsave" can never run.  Written on the vCPU thread,
 * page-by-page, in-place (create/truncate), once per dump rule hit. */
static const char *raw_out;

/* ---------- parsing ---------- */

static uint64_t parse_u64(const char *s)
{
    return g_ascii_strtoull(s, NULL, (s[0] == '0' && s[1] == 'x') ? 16 : 10);
}

/* range token "<start>-<end>" or bare "<addr>" */
static void parse_range(const char *s, uint64_t *a, uint64_t *b)
{
    const char *d = strchr(s, '-');
    if (d) {
        size_t n = d - s;
        char *start = g_strndup(s, n);
        *a = parse_u64(start);
        *b = parse_u64(d + 1);
        g_free(start);
    } else {
        *a = *b = parse_u64(s);
    }
}

static enum qemu_plugin_mem_rw parse_rw(const char *s, bool *ok)
{
    *ok = true;
    if (!g_ascii_strcasecmp(s, "r"))  return QEMU_PLUGIN_MEM_R;
    if (!g_ascii_strcasecmp(s, "w"))  return QEMU_PLUGIN_MEM_W;
    if (!g_ascii_strcasecmp(s, "rw") ||
        !g_ascii_strcasecmp(s, "wr")) return QEMU_PLUGIN_MEM_RW;
    *ok = false;
    return QEMU_PLUGIN_MEM_R;
}

static bool parse_event(char *tok, Event *ev)
{
    char *colon = strchr(tok, ':');
    if (!colon) {
        return false;
    }
    size_t nk = colon - tok;
    char *rest = colon + 1;

    if (nk == 1 && tok[0] == 'A') {
        ev->kind = EV_ADDR;
        ev->a = parse_u64(rest);
        ev->b = 0;
        return true;
    }
    if (nk == 2 && tok[0] == 'A' && tok[1] == 'R') {
        ev->kind = EV_ARANGE;
        parse_range(rest, &ev->a, &ev->b);
        return true;
    }
    if (nk == 1 && tok[0] == 'I') {
        char *c2 = strchr(rest, ':');
        if (!c2) {
            return false;
        }
        size_t n = c2 - rest;
        char *val = g_strndup(rest, n);
        ev->kind = EV_INSN;
        ev->a = parse_u64(val);
        ev->b = parse_u64(c2 + 1);
        g_free(val);
        return true;
    }
    if (nk == 1 && tok[0] == 'M') {
        char *c2 = strchr(rest, ':');
        if (!c2) {
            return false;
        }
        size_t n = c2 - rest;
        char *rw = g_strndup(rest, n);
        bool ok;
        ev->rw = parse_rw(rw, &ok);
        g_free(rw);
        if (!ok) {
            return false;
        }
        ev->kind = EV_MEM;
        parse_range(c2 + 1, &ev->a, &ev->b);
        has_mem_rule = true;
        if (ev->rw == QEMU_PLUGIN_MEM_R) {
            mem_rw = QEMU_PLUGIN_MEM_R;
        } else if (mem_rw == QEMU_PLUGIN_MEM_R) {
            mem_rw = QEMU_PLUGIN_MEM_RW;
        } else if (mem_rw == QEMU_PLUGIN_MEM_W) {
            mem_rw = QEMU_PLUGIN_MEM_RW;
        } else {
            mem_rw = ev->rw;
        }
        return true;
    }
    return false;
}

static void parse_line(char *line)
{
    g_auto(GStrv) t = g_strsplit_set(line, " \t", 6);
    if (!t[0] || t[0][0] == '\0') {
        return;
    }

    if (!g_strcmp0(t[0], "width")) {
        width = t[1] ? (int64_t)parse_u64(t[1]) : -1;
        return;
    }

    if (!t[1]) {
        return;
    }
    Rule *r = g_new0(Rule, 1);
    if (!r) {
        return;
    }
    r->dump_max = 1;

    if (!g_strcmp0(t[0], "begin")) {
        if (!parse_event(t[1], &r->ev)) { g_free(r); return; }
        r->kind = GT_BEGIN;
        has_begin = true;
    } else if (!g_strcmp0(t[0], "end")) {
        if (!parse_event(t[1], &r->ev)) { g_free(r); return; }
        r->kind = GT_END;
    } else if (!g_strcmp0(t[0], "report")) {
        if (!parse_event(t[1], &r->ev)) { g_free(r); return; }
        r->kind = GT_REPORT;
    } else if (!g_strcmp0(t[0], "dump") && t[2] && t[3]) {
        if (!parse_event(t[1], &r->ev)) { g_free(r); return; }
        r->kind = GT_DUMP;
        r->dump_addr = parse_u64(t[2]);
        r->dump_len = (size_t)parse_u64(t[3]);
        r->dump_max = t[4] ? parse_u64(t[4]) : 1;
    } else {
        g_free(r);
        return;
    }

    if (r->ev.kind != EV_MEM) {
        need_universal = true;
    }
    if (!rules) {
        rules = g_ptr_array_new();
    }
    g_ptr_array_add(rules, r);
}

static bool load_config(const char *path)
{
    char *contents;
    gsize len;
    GError *err = NULL;
    if (!g_file_get_contents(path, &contents, &len, &err)) {
        fprintf(stderr, "oct_isasm: cannot read %s: %s\n", path,
                err ? err->message : "?");
        g_clear_error(&err);
        return false;
    }
    gchar **lines = g_strsplit(contents, "\n", -1);
    for (gchar **l = lines; *l; l++) {
        gchar *s = g_strstrip(*l);
        if (s[0] == '\0' || s[0] == '#') {
            continue;
        }
        parse_line(s);
    }
    g_strfreev(lines);
    g_free(contents);
    return true;
}

/* ---------- output ---------- */

static const char *evstr(const Event *ev)
{
    switch (ev->kind) {
    case EV_ADDR:  return "A";
    case EV_ARANGE:return "AR";
    case EV_INSN:  return "I";
    case EV_MEM:   return "M";
    }
    return "?";
}

static void fmt_event(const Event *ev, GString *s)
{
    g_string_append_printf(s, "%s:", evstr(ev));
    switch (ev->kind) {
    case EV_ADDR:
        g_string_append_printf(s, "0x%"PRIx64, ev->a);
        break;
    case EV_ARANGE:
        g_string_append_printf(s, "0x%"PRIx64"-0x%"PRIx64, ev->a, ev->b);
        break;
    case EV_INSN:
        g_string_append_printf(s, "0x%"PRIx64":0x%"PRIx64, ev->a, ev->b);
        break;
    case EV_MEM:
        g_string_append_printf(s, "%s:0x%"PRIx64"-0x%"PRIx64,
                               ev->rw == QEMU_PLUGIN_MEM_R ? "r" :
                               (ev->rw == QEMU_PLUGIN_MEM_W ? "w" : "rw"),
                               ev->a, ev->b);
        break;
    }
}

static void hexdump_at(uint64_t vaddr, size_t len)
{
    GByteArray *buf = g_byte_array_new();
    if (!qemu_plugin_read_memory_vaddr(vaddr, buf, len)) {
        qemu_plugin_outs("    <dump: read failed>\n");
        g_byte_array_free(buf, true);
        return;
    }
    for (gsize off = 0; off < buf->len; off += 16) {
        GString *s = g_string_new(NULL);
        g_string_append_printf(s, "    %04zx: ", off);
        gsize n = MIN(buf->len - off, 16);
        for (gsize i = 0; i < 16; i++) {
            if (i < n) {
                g_string_append_printf(s, "%02x ", buf->data[off + i]);
            } else {
                g_string_append(s, "   ");
            }
        }
        g_string_append(s, " |");
        for (gsize i = 0; i < n; i++) {
            guint8 c = buf->data[off + i];
            g_string_append_c(s, g_ascii_isprint(c) ? c : '.');
        }
        g_string_append_c(s, '|');
        g_string_append_c(s, '\n');
        qemu_plugin_outs(s->str);
        g_string_free(s, true);
    }
    g_byte_array_free(buf, true);
}

static void G_GNUC_PRINTF(1, 2) outs_headf(const char *fmt, ...);

static void rawwrite(const char *path, uint64_t vaddr, size_t len)
{
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        qemu_plugin_outs("    <rawdump: cannot open output file>\n");
        return;
    }
    size_t done = 0;
    while (done < len) {
        size_t want = MIN(len - done, 4096);
        GByteArray *buf = g_byte_array_new();
        if (!qemu_plugin_read_memory_vaddr(vaddr + done, buf, want)) {
            qemu_plugin_outs("    <rawdump: read failed>\n");
            g_byte_array_free(buf, true);
            break;
        }
        if (fwrite(buf->data, 1, buf->len, fp) != buf->len) {
            g_byte_array_free(buf, true);
            break;
        }
        done += buf->len;
        g_byte_array_free(buf, true);
    }
    fclose(fp);
    outs_headf("    -> rawdump wrote %zu bytes to %s", done, path);
}

static void G_GNUC_PRINTF(1, 2) outs_headf(const char *fmt, ...)
{
    GString *s = g_string_new(NULL);
    g_string_append_printf(s, "+%"G_GINT64_FORMAT"us  ", g_get_monotonic_time() - t0);
    va_list ap;
    va_start(ap, fmt);
    g_string_append_vprintf(s, fmt, ap);
    va_end(ap);
    g_string_append_c(s, '\n');
    qemu_plugin_outs(s->str);
    g_string_free(s, true);
}

static void maybe_print_header(void)
{
    if (header_done) {
        return;
    }
    header_done = true;
    outs_headf("[oct_isasm] rules=%u begin=%d width=%"G_GINT64_FORMAT,
               rules ? rules->len : 0, has_begin, width);
}

/* take an action for a single matched rule (begin/end/report/dump) */
static void rule_emit(Rule *r, uint64_t vaddr, uint64_t pc, uint32_t op,
                      const char *disas, bool is_mem, bool is_store,
                      const qemu_plugin_mem_value *mv)
{
    switch (r->kind) {
    case GT_BEGIN:
        if (r->latched) {
            break;                   /* one-shot: silently suppress re-open */
        }
        if (!stream_active) {
            stream_active = true;
            stream_remaining = width;
            open_rule = r;
            outs_headf("=== stream BEGIN  %s", disas ? disas : "");
        } else {
            outs_headf("=== stream BEGIN(ignored, already active)  %s",
                       disas ? disas : "");
        }
        break;
    case GT_END:
        stream_active = false;
        open_rule = NULL;             /* explicit end: allow future re-BEGIN */
        outs_headf("=== stream END  %s", disas ? disas : "");
        break;
    case GT_REPORT:
        GString *rep = g_string_new(NULL);
        fmt_event(&r->ev, rep);
        if (is_mem && mv) {
            uint64_t v = 0;
            switch (mv->type) {
            case QEMU_PLUGIN_MEM_VALUE_U8:  v = mv->data.u8; break;
            case QEMU_PLUGIN_MEM_VALUE_U16: v = mv->data.u16; break;
            case QEMU_PLUGIN_MEM_VALUE_U32: v = mv->data.u32; break;
            case QEMU_PLUGIN_MEM_VALUE_U64: v = mv->data.u64; break;
            default: break;
            }
            g_string_append_printf(rep, " PC=0x%"PRIx64" paddr=0x%"PRIx64" %s=%"PRIx64" @ %s",
                                   pc, vaddr, is_store ? "store" : "value", v,
                                   disas ? disas : "");
        } else {
            g_string_append_printf(rep, " PC=0x%"PRIx64" 0x%"PRIx64" %s", pc,
                                   vaddr, disas ? disas : "");
        }
        outs_headf("REPORT %s", rep->str);
        g_string_free(rep, true);
        break;
    case GT_DUMP:
        if (r->dump_hits < r->dump_max) {
            r->dump_hits++;
            GString *dmp = g_string_new(NULL);
            fmt_event(&r->ev, dmp);
            outs_headf("DUMP %s 0x%"PRIx64" len %zu", dmp->str,
                       r->dump_addr, r->dump_len);
            g_string_free(dmp, true);
            hexdump_at(r->dump_addr, r->dump_len);
            if (raw_out) {
                rawwrite(raw_out, r->dump_addr, r->dump_len);
            }
        }
        break;
    }
}

/* ---------- callbacks ---------- */

/* universal per-insn exec cb: drives the stream + matches non-MEM events */
static void vcpu_insn_exec(unsigned int vcpu_index, void *udata)
{
    InsnInfo *ii = udata;

    if (stream_active) {
        outs_headf("S 0x%"PRIx64"  %08"PRIx32"  %s", ii->vaddr, ii->op, ii->disas);
        if (stream_remaining > 0) {
            stream_remaining--;
            if (stream_remaining == 0) {
                stream_active = false;
                /* width close = safety net: latch this BEGIN one-shot so a hot
                 * loop cannot silently reopen an unbounded trace. An explicit
                 * `end` keeps re-begin working for multi-pass tracing. */
                if (open_rule) {
                    open_rule->latched = true;
                    open_rule = NULL;
                }
                outs_headf("=== stream END (width, latched)");
            }
        }
    }

    if (need_universal) {
        for (guint i = 0; i < rules->len; i++) {
            Rule *r = g_ptr_array_index(rules, i);
            if (r->ev.kind == EV_MEM) {
                continue;
            }
            bool hit = false;
            switch (r->ev.kind) {
            case EV_ADDR:  hit = (ii->vaddr == r->ev.a); break;
            case EV_ARANGE:hit = (ii->vaddr >= r->ev.a && ii->vaddr <= r->ev.b); break;
            case EV_INSN:  hit = ((ii->op & r->ev.b) == r->ev.a); break;
            case EV_MEM:   break;
            }
            if (hit) {
                rule_emit(r, ii->vaddr, ii->vaddr, ii->op, ii->disas,
                          false, false, NULL);
            }
        }
    }
}

/* memory access cb: matches MEM events (begin/end/report/dump) */
static void vcpu_mem(unsigned int vcpu_index, qemu_plugin_meminfo_t info,
                     uint64_t vaddr, void *udata)
{
    InsnInfo *ii = udata;            /* insn owning this access: gives PC */
    const char *dis = ii ? ii->disas : "";
    uint64_t pc = ii ? ii->vaddr : 0;
    uint64_t phys = vaddr;
    struct qemu_plugin_hwaddr *hw = qemu_plugin_get_hwaddr(info, vaddr);
    if (hw) {
        phys = qemu_plugin_hwaddr_phys_addr(hw);
    }
    bool is_store = qemu_plugin_mem_is_store(info);
    qemu_plugin_mem_value val = qemu_plugin_mem_get_value(info);

    for (guint i = 0; i < rules->len; i++) {
        Rule *r = g_ptr_array_index(rules, i);
        if (r->ev.kind != EV_MEM) {
            continue;
        }
        if (phys < r->ev.a || phys > r->ev.b) {
            continue;
        }
        if (!(r->ev.rw == QEMU_PLUGIN_MEM_RW ||
              (is_store && r->ev.rw == QEMU_PLUGIN_MEM_W) ||
              (!is_store && r->ev.rw == QEMU_PLUGIN_MEM_R))) {
            continue;
        }
        rule_emit(r, phys, pc, 0, dis, true, is_store, &val);
    }
}

static void vcpu_tb_trans(struct qemu_plugin_tb *tb, void *userdata)
{
    maybe_print_header();

    size_t n = qemu_plugin_tb_n_insns(tb);
    for (size_t i = 0; i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);

        if (need_universal || has_begin) {
            InsnInfo *ii = g_new0(InsnInfo, 1);
            ii->vaddr = qemu_plugin_insn_vaddr(insn);
            ii->disas = qemu_plugin_insn_disas(insn);
            unsigned char raw[8] = {0};
            size_t rlen = qemu_plugin_insn_data(insn, raw, sizeof(raw));
            ii->op = (rlen >= 4)
                ? ((uint32_t)raw[0] << 24 | raw[1] << 16 | raw[2] << 8 | raw[3])
                : 0;
            /* register for universal tracing/detection */
            qemu_plugin_register_vcpu_insn_exec_cb(insn, vcpu_insn_exec,
                                                   QEMU_PLUGIN_CB_NO_REGS, ii);
        }

        if (has_mem_rule) {
            InsnInfo *mi = g_new0(InsnInfo, 1);
            mi->vaddr = qemu_plugin_insn_vaddr(insn);
            mi->disas = qemu_plugin_insn_disas(insn);
            qemu_plugin_register_vcpu_mem_cb(insn, vcpu_mem,
                                             QEMU_PLUGIN_CB_NO_REGS,
                                             mem_rw, mi);
        }
    }
}

static void plugin_exit(void *p)
{
    if (stream_active) {
        outs_headf("=== stream still active at exit");
    }
    g_clear_pointer(&rules, g_ptr_array_unref);
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id,
                                           const qemu_info_t *info,
                                           int argc, char **argv)
{
    for (int i = 0; i < argc; i++) {
        g_auto(GStrv) kv = g_strsplit(argv[i], "=", 2);
        if (g_strcmp0(kv[0], "triggers") == 0 && kv[1]) {
            if (!load_config(kv[1])) {
                return -1;
            }
        }
        if (g_strcmp0(kv[0], "rawout") == 0 && kv[1]) {
            raw_out = g_strdup(kv[1]);
        }
    }

    if (!rules) {
        rules = g_ptr_array_new();
    }
    need_universal = need_universal || has_begin;
    t0 = g_get_monotonic_time();

    if (has_mem_rule) {
        /* mem_rw already merged during parse */
    }

    qemu_plugin_register_vcpu_tb_trans_cb(id, vcpu_tb_trans, NULL);
    qemu_plugin_register_atexit_cb(id, plugin_exit, NULL);
    return 0;
}