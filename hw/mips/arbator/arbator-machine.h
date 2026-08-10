/*
 * Arbator MIPS machine helpers implemented in arbator.c.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ARBATOR_MACHINE_H
#define ARBATOR_MACHINE_H

#include "qemu/osdep.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/net/switch_core.h"
#include "chardev/char.h"
#include "arbator-internal.h"

typedef enum ArbatorKernelFormat {
    ARBATOR_KERNEL_NONE,
    ARBATOR_KERNEL_ELF,
    ARBATOR_KERNEL_UIMAGE,
    ARBATOR_KERNEL_RAW,
} ArbatorKernelFormat;

void arbator_machine_prepare(ArbatorMachineCtx *ctx);

/* Returns ARBATOR_KERNEL_NONE (without exiting) if nothing was loaded. */
ArbatorKernelFormat arbator_load_kernel(MachineState *ms,
                                        const ArbatorPlatformDesc *desc,
                                        uint64_t *entry, uint64_t *load_end);

DeviceState *arbator_create_uart(Chardev *chr, unsigned regshift, qemu_irq irq);

void arbator_map_alias(Object *owner, const char *name, MemoryRegion *alias,
                       MemoryRegion *src, hwaddr src_offset, hwaddr size,
                       hwaddr base);

#endif /* ARBATOR_MACHINE_H */
