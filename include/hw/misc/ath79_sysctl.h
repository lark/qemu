/*
 * Atheros AR7xxx/AR9xxx/QCA956x system controller: RESET block, PLL block
 * and a DDR controller stub.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_ATH79_SYSCTL_H
#define HW_MISC_ATH79_SYSCTL_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_ATH79_SYSCTL "ath79-sysctl"
OBJECT_DECLARE_SIMPLE_TYPE(Ath79SysctlState, ATH79_SYSCTL)

#define ATH79_REV_ID_MAJOR_AR934X    0x0100
#define ATH79_REV_ID_MAJOR_QCA956X   0x0150

typedef enum Ath79SysctlSoC {
    ATH79_SYSCTL_SOC_AR933X,    /* AR9331: bootstrap 0xAC, 2-reg PLL */
    ATH79_SYSCTL_SOC_AR934X,    /* AR934x/QCA955x: bootstrap 0xB0, 3-reg PLL */
    ATH79_SYSCTL_SOC_QCA953X,   /* QCA953x: bootstrap 0xB0, 3-reg PLL */
    ATH79_SYSCTL_SOC_QCA956X,   /* QCA956x: bootstrap 0xB0, 5-reg PLL */
} Ath79SysctlSoC;

struct Ath79SysctlState {
    SysBusDevice parent_obj;

    MemoryRegion reset_iomem;   /* RESET block, 0x18060000 + 0x100 */
    MemoryRegion pll_iomem;     /* PLL block,   0x18050000 + 0x100 */
    MemoryRegion ddr_iomem;     /* DDR controller stub, 0x18000000 + 4 KiB */

    Ath79SysctlSoC soc;         /* selects the register map and PLL encoding */
    uint64_t cpu_freq_hz;       /* CPU PLL target frequency */

    uint32_t rev_id;            /* offset 0x90: SoC ID + revision */
    uint32_t bootstrap;         /* offset 0x0c: boot strap pins   */
    uint32_t bootstrap_b0;      /* 0xAC on AR933X, 0xB0 otherwise */

    /* PLL block, QCA956x/QCA9561 layout (0x00..0x10).  Guest-visible bits:
     * CPU/DDR_CONFIG: OUTDIV at [21:19]/[25:23], REFDIV at [16:12]/[20:16];
     * CONFIG1[26:18]=NINT; CLK_CTRL[24]=AHB-from-DDR plus postdividers. */
    uint32_t pll_cpu_config;    /* 0x00 */
    uint32_t pll_cpu_config1;   /* 0x04 */
    uint32_t pll_ddr_config;    /* 0x08 */
    uint32_t pll_ddr_config1;   /* 0x0c */
    uint32_t pll_clk_ctrl;      /* 0x10 */
};

#endif /* HW_MISC_ATH79_SYSCTL_H */
