/*
 * Arbator ARM machine glue: machine state and board init interface.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_ARBATOR_ARBATOR_ARM_H
#define HW_ARM_ARBATOR_ARBATOR_ARM_H

#include "qemu/osdep.h"
#include "hw/arm/boot.h"
#include "hw/core/boards.h"
#include "hw/arbator/arbator.h"

/*
 * Use the same "-M arbator" name as the MIPS machine: each target builds
 * its own binary, so machine names only need to be unique per binary.
 */
#define TYPE_ARBATOR_ARM_MACHINE MACHINE_TYPE_NAME("arbator")
OBJECT_DECLARE_SIMPLE_TYPE(ArbatorArmMachineState, ARBATOR_ARM_MACHINE)

struct ArbatorArmMachineState {
    MachineState parent_obj;

    char *model;
    char *flash_image;

    /* Panel port backends from -M arbator,portN=... (see arbator-net.c). */
    ArbatorNetPorts net_ports;

    /* Boot parameters handed to arm_load_kernel(). */
    struct arm_boot_info binfo;
};

/*
 * ARM board descriptor: the generic platform descriptor plus the limits the
 * ARM machine needs.  Boards register the embedded ArbatorPlatformDesc, so
 * it has to stay the first member; arbator_arm_board_desc() turns the
 * pointer returned by the registry back into the board descriptor.
 */
typedef struct ArbatorArmBoardDesc {
    ArbatorPlatformDesc desc;

    uint32_t max_cpus;
} ArbatorArmBoardDesc;

static inline const ArbatorArmBoardDesc *
arbator_arm_board_desc(const ArbatorPlatformDesc *desc)
{
    return container_of(desc, ArbatorArmBoardDesc, desc);
}

/* Runtime context handed to the board init. */
typedef struct ArbatorArmCtx {
    MachineState *machine;
    const ArbatorPlatformDesc *desc;
} ArbatorArmCtx;

void arbator_arm_board_init(ArbatorArmCtx *ctx);

#endif /* HW_ARM_ARBATOR_ARBATOR_ARM_H */
