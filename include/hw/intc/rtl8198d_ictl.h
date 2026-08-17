/*
 * Realtek RTL8198D interrupt controller (GIMR/GISR) and TC0 timer at phys
 * 0x18003000, cascading to CPU line IP2.  The 4.4 vendor kernel is built
 * with CONFIG_MIPS_EXTERNAL_TIMER and uses TC0 as its clock event source.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_INTC_RTL8198D_ICTL_H
#define HW_INTC_RTL8198D_ICTL_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RTL8198D_ICTL "rtl8198d-ictl"
OBJECT_DECLARE_SIMPLE_TYPE(RTL8198DICTLState, RTL8198D_ICTL)

struct RTL8198DICTLState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq out;          /* cascade to CPU IP2 */
    uint32_t gimr;
    uint32_t gisr;
    uint32_t tccnr;
    uint32_t tcir;
    uint32_t tc0data;
    uint32_t cdb;
    uint64_t tc0_count;
    uint64_t period_ns;
    QEMUTimer *timer;
};

#endif /* HW_INTC_RTL8198D_ICTL_H */
