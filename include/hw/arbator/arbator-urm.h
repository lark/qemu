/*
 * Arbator unwritten-read monitor (debug aid): reports guest reads of RAM units
 * never written.  Needs CONFIG_ARBATOR_URM + -M arbator,urm=on, else every
 * entry point below is an empty inline.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARBATOR_ARBATOR_URM_H
#define HW_ARBATOR_ARBATOR_URM_H

#include <stdbool.h>

#include "exec/hwaddr.h"

#ifdef CONFIG_ARBATOR_URM

bool arbator_urm_enable(void);

/* `granule` = bytes per bitmap bit (power of two).  A read is flagged
 * unwritten only when every window covering it lacks the bit. */
void arbator_urm_add_region(const char *name, uint64_t base, uint64_t size,
                            uint32_t granule);

void arbator_urm_add_region_alias(const char *name, const char *target,
                                  uint64_t base, uint64_t size);

/* Publish the bitmap once the machine's RAM windows exist. */
void arbator_urm_publish(void);

void arbator_urm_mark(hwaddr pa, size_t len);

#else /* !CONFIG_ARBATOR_URM */

static inline bool arbator_urm_enable(void) { return false; }
static inline void arbator_urm_add_region(const char *name, uint64_t base,
                                          uint64_t size, uint32_t granule) { }
static inline void arbator_urm_add_region_alias(const char *name,
                                                const char *target,
                                                uint64_t base, uint64_t size) { }
static inline void arbator_urm_publish(void) { }
static inline void arbator_urm_mark(hwaddr pa, size_t len) { }

#endif /* CONFIG_ARBATOR_URM */

#endif /* HW_ARBATOR_ARBATOR_URM_H */
