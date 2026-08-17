/*
 * Realtek RTL8198D memory controller (0x18001000) and OCP PLL (0x18000000).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/misc/rtl8198d_mc.h"
#include "hw/core/qdev.h"
#include "qemu/module.h"

/* ===================================================================
 * Memory controller, phys 0x18001000 (rtl83xx layout): MC_MCR (DRAM type),
 * MC_DCR (bank/row/column), MC_DTCR (timing).  MSDK stage1 sizes DRAM from
 * MCR/DCR; a 0 read reports a bogus "Physical 1 MiB".
 * =================================================================== */
#define RTL_MC_MCR    0x00
#define RTL_MC_DCR    0x04
#define RTL_MC_DTCR   0x08

/* MC_MCR[30:28] = 2 -> DDR3 (stage1 computes dram_type = (MCR >> 28) + 1);
 * the SiP part is 256 MiB DDR3. */
#define RTL_MC_MCR_VAL   0x20000000   /* -> DDR3 */
/* MC_DCR size fields: (DCR>>28)&3=0, (DCR>>20)&0xf=4, (DCR>>16)&0xf=4
 * -> index 28 -> 256 MiB SiP DRAM. */
#define RTL_MC_DCR_VAL   0x00440000   /* -> 256 MiB */
#define RTL_MC_DTCR_VAL  0xFFFF05C0

static uint64_t rtl_mc_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr) {
    case RTL_MC_MCR:  return RTL_MC_MCR_VAL;
    case RTL_MC_DCR:  return RTL_MC_DCR_VAL;
    case RTL_MC_DTCR: return RTL_MC_DTCR_VAL;
    default:          return 0;
    }
}

static void rtl_mc_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
}

static const MemoryRegionOps rtl_mc_ops = {
    .read  = rtl_mc_read,
    .write = rtl_mc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* ===================================================================
 * APRO/OCP clock controller (clk-rtl8198d): OCP PLL CTRL0 (0x200), CTRL3
 * (0x20c) and OC0_CMUGCR (0x380) feed pll_ocp_freq_mhz(); the LX divider at
 * phys 0x1b01f054 gives LX = 1000/((reg&0xf)+5) MHz.  Reset values 0 yield
 * CPU/OCP 100 MHz and LX 200 MHz, matching the platform boot log.
 * =================================================================== */
#define RTL_OCP_PLL_CTRL0  0x200   /* phys 0x18000200 */
#define RTL_OCP_PLL_CTRL3  0x20c   /* phys 0x1800020c */
#define RTL_OC0_CMUGCR     0x380   /* phys 0x18000380 */

static uint64_t rtl_clk_read(void *opaque, hwaddr addr, unsigned size)
{
    RTL8198DMCState *s = opaque;

    switch (addr) {
    case RTL_OCP_PLL_CTRL0: return s->ocp_pll_ctrl0;
    case RTL_OCP_PLL_CTRL3: return s->ocp_pll_ctrl3;
    case RTL_OC0_CMUGCR:    return s->oc0_cmugcr;
    default:                return 0;
    }
}

static void rtl_clk_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    RTL8198DMCState *s = opaque;

    switch (addr) {
    case RTL_OCP_PLL_CTRL0: s->ocp_pll_ctrl0 = val; break;
    case RTL_OCP_PLL_CTRL3: s->ocp_pll_ctrl3 = val; break;
    case RTL_OC0_CMUGCR:    s->oc0_cmugcr = val;    break;
    default: break;
    }
}

static const MemoryRegionOps rtl_clk_ops = {
    .read  = rtl_clk_read,
    .write = rtl_clk_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rtl8198d_mc_realize(DeviceState *dev, Error **errp)
{
    RTL8198DMCState *s = RTL8198D_MC(dev);

    memory_region_init_io(&s->mc, OBJECT(dev), &rtl_mc_ops, NULL,
                          "rtl.mc", RTL8198D_MC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mc);

    memory_region_init_io(&s->pll, OBJECT(dev), &rtl_clk_ops, s,
                          "rtl.ocp-pll", RTL8198D_PLL_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->pll);
}

static void rtl8198d_mc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rtl8198d_mc_realize;
    dc->user_creatable = false;
}

static const TypeInfo rtl8198d_mc_info = {
    .name          = TYPE_RTL8198D_MC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RTL8198DMCState),
    .class_init    = rtl8198d_mc_class_init,
};

static void rtl8198d_mc_register_types(void)
{
    type_register_static(&rtl8198d_mc_info);
}

type_init(rtl8198d_mc_register_types);
