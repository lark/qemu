/*
 * Helpers shared by the Octeon CSR device models.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARBATOR_OCTEON_CSR_H
#define HW_ARBATOR_OCTEON_CSR_H

#include <stdbool.h>
#include <stdint.h>
#include <glib.h>
#include "exec/hwaddr.h"

/* Big-endian 64-bit CSR split into two 32-bit accesses. */
static inline uint64_t octeon_read64(uint64_t value, hwaddr addr,
                                     unsigned size)
{
    if (size == 4) {
        return (addr & 4) ? (value & 0xffffffffU) : (value >> 32);
    }
    return value;
}

static inline uint64_t octeon_write64(uint64_t old, hwaddr addr,
                                      uint64_t value, unsigned size)
{
    if (size == 4) {
        if (addr & 4) {
            return (old & 0xffffffff00000000ULL) | (value & 0xffffffffU);
        }
        return (old & 0xffffffffULL) | ((value & 0xffffffffU) << 32);
    }
    return value;
}

/* Sparse CSR store keyed by register offset. */
static inline guint octeon_uint64_hash(gconstpointer v)
{
    uint64_t value = *(const uint64_t *)v;

    return value ^ (value >> 32);
}

static inline gboolean octeon_uint64_equal(gconstpointer a, gconstpointer b)
{
    return *(const uint64_t *)a == *(const uint64_t *)b;
}

static inline bool octeon_reg_lookup(GHashTable *regs, uint64_t reg,
                                     uint64_t *value)
{
    uint64_t *stored = g_hash_table_lookup(regs, &reg);

    if (!stored) {
        return false;
    }
    *value = *stored;
    return true;
}

static inline void octeon_reg_store(GHashTable *regs, uint64_t reg,
                                    uint64_t value)
{
    uint64_t *key = g_new(uint64_t, 1);
    uint64_t *stored = g_new(uint64_t, 1);

    *key = reg;
    *stored = value;
    g_hash_table_replace(regs, key, stored);
}

#endif /* HW_ARBATOR_OCTEON_CSR_H */
