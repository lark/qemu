/*
 * Arbator unwritten-read monitor - private plugin ABI
 *
 * Layout of the "ever written" bitmap handed from the arbator URM module
 * (hw/arbator/urm/arbator-urm.c) to its TCG plugin.  This is a debug-only
 * interface, not part of the stable QEMU plugin API; without
 * CONFIG_ARBATOR_URM the query function returns false.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARBATOR_QEMU_PLUGIN_URM_H
#define HW_ARBATOR_QEMU_PLUGIN_URM_H

#include <stdbool.h>
#include <stdint.h>

#ifndef QEMU_PLUGIN_API
#if defined(_WIN32) || defined(__CYGWIN__)
#define QEMU_PLUGIN_API __declspec(dllexport)
#else
#define QEMU_PLUGIN_API
#endif
#endif

#define ARBATOR_URM_MAGIC        0x41424255524d3031ULL  /* "ABBURM01" */
#define ARBATOR_URM_VERSION      1
#define ARBATOR_URM_MAX_REGIONS  4
#define ARBATOR_URM_NAME_LEN     24

/* Shared block: header, then region descriptors, then the bitmap. */
typedef struct ArbatorUrmHeader {
    uint64_t magic;
    uint32_t version;
    uint32_t region_count;
    uint64_t regions_off;   /* byte offset of the descriptor array */
    uint64_t bitmap_off;    /* byte offset of the bitmap */
    uint64_t bitmap_bytes;
} ArbatorUrmHeader;

typedef struct ArbatorUrmRegionDesc {
    char     name[ARBATOR_URM_NAME_LEN];
    uint64_t base;          /* guest physical base */
    uint64_t size;          /* bytes, a multiple of granule */
    uint64_t map_off;       /* byte offset into the bitmap */
    uint32_t granule;       /* bytes per bitmap bit */
    uint32_t reserved;
} ArbatorUrmRegionDesc;

typedef struct ArbatorUrmInfo {
    const ArbatorUrmHeader *header;
    const ArbatorUrmRegionDesc *regions;
    const uint8_t *bitmap;
} ArbatorUrmInfo;

/**
 * qemu_plugin_arb_urm_get_info() - fetch the URM bitmap layout
 * @out: receives header, region array and bitmap once published
 *
 * Returns false until the machine has published the bitmap.
 */
QEMU_PLUGIN_API
bool qemu_plugin_arb_urm_get_info(ArbatorUrmInfo *out);

#endif /* HW_ARBATOR_QEMU_PLUGIN_URM_H */
