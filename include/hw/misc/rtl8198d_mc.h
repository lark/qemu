/*
 * Realtek RTL8198D memory controller (0x18001000) and OCP PLL (0x18000000);
 * the MSDK stage1 sizes DRAM from the MC and times the CPU from the PLL.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RTL8198D_MC_H
#define HW_MISC_RTL8198D_MC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RTL8198D_MC "rtl8198d-mc"
OBJECT_DECLARE_SIMPLE_TYPE(RTL8198DMCState, RTL8198D_MC)

#define RTL8198D_MC_MMIO_SIZE   0x100
#define RTL8198D_PLL_MMIO_SIZE  0x1000

struct RTL8198DMCState {
    SysBusDevice parent_obj;

    MemoryRegion mc;    /* sysbus region 0: MC at 0x18001000 */

    MemoryRegion pll;   /* sysbus region 1: OCP PLL at 0x18000000 */

    uint32_t ocp_pll_ctrl0;
    uint32_t ocp_pll_ctrl3;
    uint32_t oc0_cmugcr;
};

#endif /* HW_MISC_RTL8198D_MC_H */
