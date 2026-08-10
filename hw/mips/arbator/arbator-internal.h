/*
 * Arbator MIPS internal interface shared by the per-vendor machine init
 * paths (ath79, Realtek, Octeon).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ARBATOR_MIPS_INTERNAL_H
#define ARBATOR_MIPS_INTERNAL_H

#include "qemu/osdep.h"
#include "hw/core/boards.h"
#include "target/mips/cpu.h"
#include "target/mips/cpu-qom.h"
#include "arbator.h"            /* hw/mips/arbator/arbator.h */

/* Runtime context handed to each per-vendor machine init. */
typedef struct ArbatorMachineCtx {
    MachineState *machine;
    const ArbatorPlatformDesc *desc;
    MIPSCPU *cpu;
} ArbatorMachineCtx;

/* Create the MIPS CPU, wire its IRQ/clock and install the reset handler. */
MIPSCPU *arbator_create_cpu(MachineState *machine,
                            const ArbatorPlatformDesc *desc);

void arbator_ath79_machine_init(ArbatorMachineCtx *ctx);
void arbator_rtl_machine_init(ArbatorMachineCtx *ctx);
void arbator_octeon_machine_init(ArbatorMachineCtx *ctx);

#endif /* ARBATOR_MIPS_INTERNAL_H */
