/*
 * Arbator Platform Emulation - model-side boot write
 *
 * Writes a buffer to guest physical memory and records the range for the
 * unwritten-read monitor (a no-op unless that debug facility is enabled).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARBATOR_ARBATOR_BOOT_H
#define HW_ARBATOR_ARBATOR_BOOT_H

#include "exec/hwaddr.h"

void arbator_boot_write(hwaddr pa, const void *buf, size_t len);

#endif /* HW_ARBATOR_ARBATOR_BOOT_H */
