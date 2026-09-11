/*
 * Arbator Platform Emulation - unwritten-read monitor (debug aid)
 *
 * Keeps one "ever written" bit per guest-physical unit of the machine's RAM
 * windows and hands the bitmap to a TCG plugin that reports guest reads of
 * units nothing ever wrote.  When CONFIG_ARBATOR_URM is off this file provides
 * a stub so the plugin ABI symbol remains available.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include CONFIG_DEVICES
#include "qemu/bitops.h"
#include "qemu/error-report.h"
#include "qemu/host-utils.h"
#include "hw/arbator/arbator-urm.h"
#include "hw/arbator/qemu-plugin-urm.h"

#ifdef CONFIG_ARBATOR_URM

typedef struct ArbatorUrmRegionState {
    char     name[ARBATOR_URM_NAME_LEN];
    uint64_t base;
    uint64_t size;
    uint32_t granule;
    int      alias_of;     /* region index owning the bitmap, or -1 */
    uint64_t map_off;      /* byte offset into the published bitmap */
    uint64_t bits_bytes;
    uint8_t *bits;         /* shared with aliases */
} ArbatorUrmRegionState;

static struct {
    bool enabled;
    bool published;
    unsigned count;
    ArbatorUrmRegionState region[ARBATOR_URM_MAX_REGIONS];
    uint8_t *map;
} urm;

bool arbator_urm_enable(void)
{
    urm.enabled = true;
    return true;
}

static void urm_add_region(const char *name, uint64_t base, uint64_t size,
                           uint32_t granule, int alias_of)
{
    ArbatorUrmRegionState *r;

    if (!urm.enabled || urm.published) {
        return;
    }
    if (urm.count >= ARBATOR_URM_MAX_REGIONS) {
        warn_report("URM: region '%s' dropped (max %d)", name,
                    ARBATOR_URM_MAX_REGIONS);
        return;
    }
    if (!size || !is_power_of_2(granule) || (base & (granule - 1)) ||
        (size & (granule - 1))) {
        warn_report("URM: region '%s' rejected (size/granule alignment)",
                    name);
        return;
    }
    if (alias_of >= 0 && size > urm.region[alias_of].size) {
        warn_report("URM: alias '%s' rejected (larger than target region)",
                    name);
        return;
    }

    r = &urm.region[urm.count];
    g_strlcpy(r->name, name, sizeof(r->name));
    r->base = base;
    r->size = size;
    r->granule = granule;
    r->alias_of = alias_of;

    if (alias_of < 0) {
        r->bits_bytes = ROUND_UP(DIV_ROUND_UP(size / granule, 8), 8);
        r->bits = g_malloc0(r->bits_bytes);
    } else {
        r->bits_bytes = urm.region[alias_of].bits_bytes;
        r->bits = urm.region[alias_of].bits;
    }
    urm.count++;
}

void arbator_urm_add_region(const char *name, uint64_t base, uint64_t size,
                            uint32_t granule)
{
    urm_add_region(name, base, size, granule, -1);
}

void arbator_urm_add_region_alias(const char *name, const char *target,
                                  uint64_t base, uint64_t size)
{
    for (unsigned i = 0; i < urm.count; i++) {
        if (!strcmp(urm.region[i].name, target)) {
            int owner = urm.region[i].alias_of >= 0
                        ? urm.region[i].alias_of : (int)i;
            urm_add_region(name, base, size, urm.region[owner].granule, owner);
            return;
        }
    }
    warn_report("URM: alias '%s' has no target region '%s'", name, target);
}

void arbator_urm_publish(void)
{
    ArbatorUrmHeader *h;
    ArbatorUrmRegionDesc *d;
    uint64_t bitmap_bytes = 0;
    uint64_t regions_off = sizeof(ArbatorUrmHeader);
    uint64_t bitmap_off;

    if (!urm.enabled || urm.published || !urm.count) {
        return;
    }

    for (unsigned i = 0; i < urm.count; i++) {
        if (urm.region[i].alias_of < 0) {
            urm.region[i].map_off = bitmap_bytes;
            bitmap_bytes += urm.region[i].bits_bytes;
        }
    }
    for (unsigned i = 0; i < urm.count; i++) {
        int owner = urm.region[i].alias_of;
        if (owner >= 0) {
            urm.region[i].map_off = urm.region[owner].map_off;
        }
    }

    bitmap_off = ROUND_UP(regions_off +
                          urm.count * sizeof(ArbatorUrmRegionDesc), 8);
    urm.map = g_malloc0(bitmap_off + bitmap_bytes);

    h = (ArbatorUrmHeader *)urm.map;
    h->magic = ARBATOR_URM_MAGIC;
    h->version = ARBATOR_URM_VERSION;
    h->region_count = urm.count;
    h->regions_off = regions_off;
    h->bitmap_off = bitmap_off;
    h->bitmap_bytes = bitmap_bytes;

    d = (ArbatorUrmRegionDesc *)(urm.map + regions_off);
    for (unsigned i = 0; i < urm.count; i++) {
        ArbatorUrmRegionState *r = &urm.region[i];
        g_strlcpy(d[i].name, r->name, sizeof(d[i].name));
        d[i].base = r->base;
        d[i].size = r->size;
        d[i].map_off = r->map_off;
        d[i].granule = r->granule;
        if (r->alias_of < 0) {
            memcpy(urm.map + bitmap_off + r->map_off, r->bits, r->bits_bytes);
        }
    }
    for (unsigned i = 0; i < urm.count; i++) {
        ArbatorUrmRegionState *r = &urm.region[i];
        if (r->alias_of < 0) {
            g_free(r->bits);
        }
        r->bits = urm.map + bitmap_off + r->map_off;
    }
    urm.published = true;

    info_report("URM: published %u region(s), %" PRIu64 " bitmap bytes",
                urm.count, bitmap_bytes);
}

void arbator_urm_mark(hwaddr pa, size_t len)
{
    uint64_t start = pa;
    uint64_t end = (uint64_t)pa + len;

    for (unsigned i = 0; i < urm.count; i++) {
        ArbatorUrmRegionState *r = &urm.region[i];
        uint64_t lo = MAX(start, r->base);
        uint64_t hi = MIN(end, r->base + r->size);
        unsigned shift;
        uint64_t u, uend;

        if (lo >= hi) {
            continue;
        }
        shift = ctz32(r->granule);
        u = (lo - r->base) >> shift;
        uend = ((hi - r->base) + r->granule - 1) >> shift;
        for (; u < uend; u++) {
            r->bits[u >> 3] |= (uint8_t)(1u << (u & 7));
        }
    }
}

bool qemu_plugin_arb_urm_get_info(ArbatorUrmInfo *out)
{
    const ArbatorUrmHeader *h = (const ArbatorUrmHeader *)urm.map;

    if (!urm.published) {
        return false;
    }
    out->header = h;
    out->regions = (const ArbatorUrmRegionDesc *)(urm.map + h->regions_off);
    out->bitmap = urm.map + h->bitmap_off;
    return true;
}

#else /* !CONFIG_ARBATOR_URM */

bool qemu_plugin_arb_urm_get_info(ArbatorUrmInfo *out)
{
    (void)out;
    return false;
}

#endif /* CONFIG_ARBATOR_URM */
