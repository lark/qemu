/*
 * Arbator ARM machine: platform descriptor lookup and dispatch to the
 * board init path.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "target/arm/cpu-qom.h"
#include "arbator-arm.h"

static void arbator_arm_machine_init(MachineState *machine)
{
    ArbatorArmMachineState *ams = ARBATOR_ARM_MACHINE(machine);
    const ArbatorArmBoardDesc *board;
    const ArbatorPlatformDesc *desc = arbator_platform_require(ams->model);
    ArbatorArmCtx ctx;

    /*
     * "-smp" may be parsed before or after "model", so the CPU limit of the
     * selected board is only checked here, once every option is in place.
     */
    board = arbator_arm_board_desc(desc);
    if (machine->smp.cpus > board->max_cpus) {
        error_report("%s: %u CPUs requested, the board supports %u "
                     "(SMP is not modelled)", desc->name, machine->smp.cpus,
                     board->max_cpus);
        exit(EXIT_FAILURE);
    }

    ctx.machine = machine;
    ctx.desc = desc;
    arbator_arm_board_init(&ctx);
}

static const char *arbator_arm_get_default_cpu_type(const MachineState *ms)
{
    const ArbatorArmMachineState *ams = ARBATOR_ARM_MACHINE(ms);
    const ArbatorPlatformDesc *desc = ams->model ?
        arbator_platform_lookup(ams->model) : NULL;

    if (desc && desc->cpu_model) {
        return desc->cpu_model;
    }
    return ARM_CPU_TYPE_NAME("cortex-a15");
}

static void arbator_arm_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Arbator ARM - network SoC board emulator";
    mc->init = arbator_arm_machine_init;
    mc->get_default_cpu_type = arbator_arm_get_default_cpu_type;
    /*
     * SMP is not modelled: the boards boot a single core and no PSCI CPU-on
     * support is provided.  A board can describe a smaller limit in
     * ArbatorArmBoardDesc::max_cpus, which the machine init enforces.
     */
    mc->max_cpus = 1;
    mc->min_cpus = 1;
    mc->default_cpus = 1;
    /* RAM size is a machine default so that "-m" always wins. */
    mc->default_ram_size = 512 * MiB;
    mc->default_ram_id = "arbator.ram";

    arbator_platform_add_str_property(oc, "model",
                                      offsetof(ArbatorArmMachineState, model),
                                      "Platform model name");
    arbator_platform_add_str_property(oc, "flash",
                                      offsetof(ArbatorArmMachineState,
                                               flash_image),
                                      "Flash image file to load");

    arbator_net_add_port_properties(oc,
                                    offsetof(ArbatorArmMachineState,
                                             net_ports));
}

static const TypeInfo arbator_arm_machine_type_info = {
    .name          = TYPE_ARBATOR_ARM_MACHINE,
    .parent        = TYPE_MACHINE,
    .class_init    = arbator_arm_machine_class_init,
    .instance_size = sizeof(ArbatorArmMachineState),
};

static void arbator_arm_register_types(void)
{
    type_register_static(&arbator_arm_machine_type_info);
}

type_init(arbator_arm_register_types);
