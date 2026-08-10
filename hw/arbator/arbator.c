/*
 * Arbator Platform Framework: registry and generic helpers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "elf.h"
#include "hw/core/loader.h"
#include "arbator.h"

#if defined(CONFIG_LZMA)
#include <lzma.h>
#endif

/* ===================================================================
 * Platform registry
 *
 * Filled at type_init time by per-arch machine glue calling
 * arbator_platform_register().  Looked up by the machine at runtime via
 * the "model" property.
 * =================================================================== */
#define ARBATOR_MAX_PLATFORMS 16

static const ArbatorPlatformDesc *platform_registry[ARBATOR_MAX_PLATFORMS];
static unsigned int num_platforms;

void arbator_platform_register(const ArbatorPlatformDesc *desc)
{
    if (num_platforms >= ARRAY_SIZE(platform_registry)) {
        error_report("arbator: platform registry full");
        return;
    }
    platform_registry[num_platforms++] = desc;
}

const ArbatorPlatformDesc *arbator_platform_lookup(const char *name)
{
    for (unsigned int i = 0; i < num_platforms; i++) {
        if (g_strcmp0(platform_registry[i]->name, name) == 0 ||
            g_strcmp0(platform_registry[i]->compatible, name) == 0) {
            return platform_registry[i];
        }
    }
    return NULL;
}

void arbator_platform_list(void)
{
    info_report("Available Arbator platforms:");
    for (unsigned int i = 0; i < num_platforms; i++) {
        info_report("  %-20s  %-20s  %s",
                    platform_registry[i]->name,
                    platform_registry[i]->vendor,
                    platform_registry[i]->model);
    }
}

/* ===================================================================
 * LZMA / kernel-buffer load helpers
 * =================================================================== */

const uint8_t *arbator_lzma_stream(const uint8_t *part, size_t part_size,
                                   size_t *stream_len)
{
    /* LZMA-alone props magic: 0x5d (dict n) 0x00 0x00 ... */
    for (size_t o = 0; o + 13 <= part_size; o++) {
        if (part[o] == 0x5d && part[o + 1] == 0x00 && part[o + 2] == 0x00) {
            *stream_len = part_size - o;
            return part + o;
        }
    }
    return NULL;
}

#if defined(CONFIG_LZMA)
#define ARBATOR_LZMA_MAX_OUTPUT (64 * MiB)
/* Decoder memory includes the dictionary, which may equal the output cap. */
#define ARBATOR_LZMA_MAX_MEMLIMIT (128 * MiB)

uint8_t *arbator_decompress_lzma(const uint8_t *in, size_t in_size,
                                 size_t *out_len)
{
    lzma_stream strm = LZMA_STREAM_INIT;

    if (lzma_alone_decoder(&strm, ARBATOR_LZMA_MAX_MEMLIMIT) != LZMA_OK) {
        return NULL;
    }
    size_t cap = 1u << 20;
    uint8_t *out = g_malloc(cap);
    size_t used = 0;
    strm.next_in = in;
    strm.avail_in = in_size;
    strm.next_out = out;
    strm.avail_out = cap;
    for (;;) {
        lzma_ret r = lzma_code(&strm, LZMA_FINISH);
        if (r == LZMA_STREAM_END) {
            break;
        }
        if (r != LZMA_OK) {
            g_free(out);
            lzma_end(&strm);
            return NULL;
        }
        if (strm.avail_out == 0) {
            used = strm.next_out - out;
            if (cap >= ARBATOR_LZMA_MAX_OUTPUT) {
                g_free(out);
                lzma_end(&strm);
                return NULL;
            }
            cap = MIN(cap * 2, (size_t)ARBATOR_LZMA_MAX_OUTPUT);
            out = g_realloc(out, cap);
            strm.next_out = out + used;
            strm.avail_out = cap - used;
        }
    }
    used = strm.next_out - out;
    *out_len = used;
    lzma_end(&strm);
    return out;
}
#endif

ssize_t arbator_load_kernel_buffer(const void *buf, size_t len,
                                   uint64_t (*translate_fn)(void *, uint64_t),
                                   void *translate_opaque,
                                   uint64_t *entry, uint64_t *low,
                                   uint64_t *high)
{
    /* Spill the buffer to a temp file for load_elf() (no public buffer
     * ELF loader). */
    gchar *tname = NULL;
    GError *gerr = NULL;
    int fd = g_file_open_tmp("qemu-arbator-kernel-XXXXXX", &tname, &gerr);
    if (fd < 0) {
        error_report("arbator: cannot create temp kernel: %s",
                     gerr ? gerr->message : "unknown");
        g_clear_error(&gerr);
        return -1;
    }
    g_clear_error(&gerr);
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, (const uint8_t *)buf + off, len - off);
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n <= 0) {
            break;
        }
        off += (size_t)n;
    }
    close(fd);
    if (off != len) {
        error_report("arbator: short write to temp kernel %s", tname);
        unlink(tname);
        g_free(tname);
        return -1;
    }

    ssize_t sz = load_elf(tname, NULL, translate_fn, translate_opaque,
                          entry, low, high, NULL, ELFDATA2MSB, EM_MIPS,
                          1, 0);
    bool ok = sz > 0;
    if (!ok) {
        error_report("arbator: %s is not a loadable vmlinux ELF", tname);
    }
    unlink(tname);
    g_free(tname);
    return ok ? sz : -1;
}
