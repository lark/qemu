/*
 * Atheros AR7xxx/AR9xxx SoC system controller emulation
 *
 * Implements the RESET register block (SoC revision ID, bootstrap pins),
 * the PLL configuration register block and the DDR controller stub.  The
 * board selects a SoC family and CPU frequency; the revision ID and PLL
 * register values are derived from them here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/ath79_sysctl.h"

/* ---- RESET block register offsets ---- */
#define ATH79_RESET_REV_ID        0x90
#define ATH79_RESET_BOOTSTRAP     0x0c

/* AR933X-specific bootstrap (ref-clk select) */
#define AR933X_RESET_BOOTSTRAP_B0 0xac
/* AR934X+ bootstrap (ref-clk select) */
#define AR934X_RESET_BOOTSTRAP_B0 0xb0

/* ---- PLL block register offsets ---- */

/* AR933X: 2 registers (CPU_CONFIG + CLOCK_CTRL) */
#define AR933X_PLL_CPU_CONFIG    0x00
#define AR933X_PLL_CLOCK_CTRL    0x08

/* AR934x / QCA953x / QCA955x: 3 registers */
#define AR934X_PLL_CPU_CONFIG    0x00
#define AR934X_PLL_DDR_CONFIG    0x04
#define AR934X_PLL_CLK_CTRL      0x08

/* QCA956x: 5 registers (NINT split into CPU_CONFIG1/DDR_CONFIG1) */
#define QCA956X_PLL_CPU_CONFIG   0x00
#define QCA956X_PLL_CPU_CONFIG1  0x04
#define QCA956X_PLL_DDR_CONFIG   0x08
#define QCA956X_PLL_DDR_CONFIG1  0x0c
#define QCA956X_PLL_CLK_CTRL     0x10

/*
 * Register map selected by the SoC family.  AR934x, QCA953x and QCA955x
 * share one map; AR933x and QCA956x differ.
 */
typedef enum Ath79SysctlLayout {
    ATH79_SYSCTL_LAYOUT_AR933X,
    ATH79_SYSCTL_LAYOUT_AR934X,
    ATH79_SYSCTL_LAYOUT_QCA956X,
} Ath79SysctlLayout;

static Ath79SysctlLayout ath79_sysctl_layout(Ath79SysctlSoC soc)
{
    switch (soc) {
    case ATH79_SYSCTL_SOC_AR933X:
        return ATH79_SYSCTL_LAYOUT_AR933X;
    case ATH79_SYSCTL_SOC_AR934X:
    case ATH79_SYSCTL_SOC_QCA953X:
        return ATH79_SYSCTL_LAYOUT_AR934X;
    case ATH79_SYSCTL_SOC_QCA956X:
        return ATH79_SYSCTL_LAYOUT_QCA956X;
    default:
        g_assert_not_reached();
    }
}

/*
 * SoC revision-ID value stored at RESET_BASE + 0x90.
 * Bits [15:4] = major ID (SoC family), bits [3:0] = minor revision.
 */
static uint32_t ath79_sysctl_rev_id(Ath79SysctlSoC soc)
{
    switch (soc) {
    case ATH79_SYSCTL_SOC_QCA956X:
        return ATH79_REV_ID_MAJOR_QCA956X | 0x1;   /* 0x0151 */
    case ATH79_SYSCTL_SOC_AR934X:
        return ATH79_REV_ID_MAJOR_AR934X | 0x1;    /* 0x0101 */
    case ATH79_SYSCTL_SOC_QCA953X:
        return 0x0141;
    case ATH79_SYSCTL_SOC_AR933X:
        return 0x00C1;
    default:
        g_assert_not_reached();
    }
}

/*
 * PLL register values.
 *
 * The PLL formula (from Linux arch/mips/ath79/clock.c) is:
 *   pll_out = ref_rate * NINT / REFDIV / (1 << OUTDIV)
 * NFRAC is fixed at 0 (integer-only), with REFDIV = 1 and OUTDIV = 0,
 * yielding
 * pll_out = ref_rate * NINT.
 */
#define AR933X_PLL_CPU_NINT_SHIFT     10
#define AR933X_PLL_CPU_NINT_MAX       63
#define AR933X_PLL_CPU_REFDIV_SHIFT   16
#define AR933X_PLL_CPU_OUTDIV_SHIFT   23

static uint32_t ath79_pll_ar933x_cpu_config(uint64_t target_hz,
                                            uint64_t ref_hz)
{
    uint32_t nint = target_hz / ref_hz;
    g_assert(nint > 0 && nint <= AR933X_PLL_CPU_NINT_MAX);
    return (nint << AR933X_PLL_CPU_NINT_SHIFT) |
           (1    << AR933X_PLL_CPU_REFDIV_SHIFT) |
           (0    << AR933X_PLL_CPU_OUTDIV_SHIFT);
}

#define AR934X_PLL_CPU_NINT_SHIFT     6
#define AR934X_PLL_CPU_NINT_MAX       63
#define AR934X_PLL_CPU_REFDIV_SHIFT   12
#define AR934X_PLL_CPU_OUTDIV_SHIFT   19
#define AR934X_PLL_DDR_NINT_SHIFT     10
#define AR934X_PLL_DDR_REFDIV_SHIFT   16
#define AR934X_PLL_DDR_OUTDIV_SHIFT   23

static uint32_t ath79_pll_ar934x_cpu_config(uint64_t target_hz,
                                            uint64_t ref_hz)
{
    uint32_t nint = target_hz / ref_hz;
    g_assert(nint > 0 && nint <= AR934X_PLL_CPU_NINT_MAX);
    return (nint << AR934X_PLL_CPU_NINT_SHIFT) |
           (1    << AR934X_PLL_CPU_REFDIV_SHIFT) |
           (0    << AR934X_PLL_CPU_OUTDIV_SHIFT);
}

static uint32_t ath79_pll_ar934x_ddr_config(uint64_t target_hz,
                                            uint64_t ref_hz)
{
    uint32_t nint = target_hz / ref_hz;
    g_assert(nint > 0 && nint <= AR934X_PLL_CPU_NINT_MAX);
    return (nint << AR934X_PLL_DDR_NINT_SHIFT) |
           (1    << AR934X_PLL_DDR_REFDIV_SHIFT) |
           (0    << AR934X_PLL_DDR_OUTDIV_SHIFT);
}

#define QCA956X_PLL_CPU_REFDIV_SHIFT   12
#define QCA956X_PLL_CPU_OUTDIV_SHIFT   19
#define QCA956X_PLL_DDR_REFDIV_SHIFT   16
#define QCA956X_PLL_DDR_OUTDIV_SHIFT   23
#define QCA956X_PLL_CONFIG1_NINT_SHIFT 18
#define QCA956X_PLL_NINT_MAX           0x1ff

static uint32_t ath79_pll_qca956x_cpu_config(uint32_t refdiv, uint32_t outdiv)
{
    return (refdiv << QCA956X_PLL_CPU_REFDIV_SHIFT) |
           (outdiv << QCA956X_PLL_CPU_OUTDIV_SHIFT);
}

static uint32_t ath79_pll_qca956x_ddr_config(uint32_t refdiv, uint32_t outdiv)
{
    return (refdiv << QCA956X_PLL_DDR_REFDIV_SHIFT) |
           (outdiv << QCA956X_PLL_DDR_OUTDIV_SHIFT);
}

static uint32_t ath79_pll_qca956x_config1_for_freq(uint64_t target_hz,
                                                   uint64_t ref_hz)
{
    uint32_t nint = target_hz / ref_hz;
    g_assert(nint > 0 && nint <= QCA956X_PLL_NINT_MAX);
    return nint << QCA956X_PLL_CONFIG1_NINT_SHIFT;
}

/*
 * DDR controller (0x18000000).
 *
 * The kernel's ath79_ddr_wb_flush() writes 0x1 to a write-buffer flush
 * register and then polls it until bit 0 clears.  The register sits at
 * ath79_ddr_wb_flush_base + reg*4 where flush_base is offset 0x9c on
 * QCA956x.  A plain RAM region initialised to 0xFF would make every such
 * poll spin forever.  Model the flush as instant: the flush registers
 * read back 0; all other controller registers read 0xFF.
 */
#define ATH79_DDR_FLUSH_BASE  0x9c
#define ATH79_DDR_FLUSH_REGS  8   /* reg = 0..7 -> 0x9c + reg*4 */

static uint64_t ath79_ddr_read(void *opaque, hwaddr addr, unsigned size)
{
    if (addr >= ATH79_DDR_FLUSH_BASE &&
        addr < ATH79_DDR_FLUSH_BASE + ATH79_DDR_FLUSH_REGS * 4) {
        return 0;   /* flush completed instantly */
    }
    return 0xFFFFFFFF;
}

static void ath79_ddr_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    /* Writing 1 to the flush register triggers an instant flush; the bit
     * self-clears, which ath79_ddr_read() models by returning 0.  Other
     * register writes are irrelevant for emulation. */
}

static const MemoryRegionOps ath79_ddr_ops = {
    .read  = ath79_ddr_read,
    .write = ath79_ddr_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

/* ===================================================================
 * RESET block MMIO
 * =================================================================== */

/* Return the bootstrap_b0 register offset for the active SoC layout. */
static hwaddr ath79_reset_bootstrap_b0_offset(Ath79SysctlLayout layout)
{
    switch (layout) {
    case ATH79_SYSCTL_LAYOUT_AR933X:
        return AR933X_RESET_BOOTSTRAP_B0;
    case ATH79_SYSCTL_LAYOUT_AR934X:
    case ATH79_SYSCTL_LAYOUT_QCA956X:
        return AR934X_RESET_BOOTSTRAP_B0;
    default:
        g_assert_not_reached();
    }
}

static uint64_t ath79_reset_read(void *opaque, hwaddr addr, unsigned size)
{
    Ath79SysctlState *s = ATH79_SYSCTL(opaque);

    switch (addr) {
    case ATH79_RESET_REV_ID:
        return s->rev_id;
    case ATH79_RESET_BOOTSTRAP:
        return s->bootstrap;
    default:
        if (addr == ath79_reset_bootstrap_b0_offset(
                        ath79_sysctl_layout(s->soc))) {
            return s->bootstrap_b0;
        }
        qemu_log_mask(LOG_UNIMP, "ath79-reset: unimplemented read  "
                      "(offset 0x%" HWADDR_PRIx ")\n", addr);
        return 0;
    }
}

static void ath79_reset_write(void *opaque, hwaddr addr,
                              uint64_t val, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "ath79-reset: unimplemented write "
                  "(offset 0x%" HWADDR_PRIx ", value 0x%" PRIx64 ")\n",
                  addr, val);
}

static const MemoryRegionOps ath79_reset_ops = {
    .read = ath79_reset_read,
    .write = ath79_reset_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

/* ===================================================================
 * PLL block MMIO
 * =================================================================== */
static uint64_t ath79_pll_read(void *opaque, hwaddr addr, unsigned size)
{
    Ath79SysctlState *s = ATH79_SYSCTL(opaque);

    switch (ath79_sysctl_layout(s->soc)) {
    case ATH79_SYSCTL_LAYOUT_AR933X:
        switch (addr) {
        case AR933X_PLL_CPU_CONFIG:  return s->pll_cpu_config;
        case AR933X_PLL_CLOCK_CTRL:  return s->pll_clk_ctrl;
        default: goto unimplemented;
        }
    case ATH79_SYSCTL_LAYOUT_AR934X:
        switch (addr) {
        case AR934X_PLL_CPU_CONFIG:  return s->pll_cpu_config;
        case AR934X_PLL_DDR_CONFIG:  return s->pll_ddr_config;
        case AR934X_PLL_CLK_CTRL:    return s->pll_clk_ctrl;
        default: goto unimplemented;
        }
    case ATH79_SYSCTL_LAYOUT_QCA956X:
        switch (addr) {
        case QCA956X_PLL_CPU_CONFIG:  return s->pll_cpu_config;
        case QCA956X_PLL_CPU_CONFIG1: return s->pll_cpu_config1;
        case QCA956X_PLL_DDR_CONFIG:  return s->pll_ddr_config;
        case QCA956X_PLL_DDR_CONFIG1: return s->pll_ddr_config1;
        case QCA956X_PLL_CLK_CTRL:    return s->pll_clk_ctrl;
        default: goto unimplemented;
        }
    default:
        g_assert_not_reached();
    }

unimplemented:
    qemu_log_mask(LOG_UNIMP, "ath79-pll: unimplemented read  "
                  "(offset 0x%" HWADDR_PRIx ")\n", addr);
    return 0;
}

static void ath79_pll_write(void *opaque, hwaddr addr,
                            uint64_t val, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "ath79-pll: unimplemented write "
                  "(offset 0x%" HWADDR_PRIx ", value 0x%" PRIx64 ")\n",
                  addr, val);
}

static const MemoryRegionOps ath79_pll_ops = {
    .read = ath79_pll_read,
    .write = ath79_pll_write,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

/* ===================================================================
 * QOM boilerplate
 * =================================================================== */
static void ath79_sysctl_realize(DeviceState *dev, Error **errp)
{
    Ath79SysctlState *s = ATH79_SYSCTL(dev);
    const uint64_t ref_hz = 25000000;

    /* The reference clock is 25 MHz (bootstrap_b0 = 0 -> 25 MHz). */
    s->rev_id = ath79_sysctl_rev_id(s->soc);
    s->pll_clk_ctrl = 0;    /* no bypass, all post-dividers = 0 */

    switch (s->soc) {
    case ATH79_SYSCTL_SOC_AR933X:
        s->pll_cpu_config = ath79_pll_ar933x_cpu_config(s->cpu_freq_hz,
                                                        ref_hz);
        break;
    case ATH79_SYSCTL_SOC_AR934X:
    case ATH79_SYSCTL_SOC_QCA953X:
        s->pll_cpu_config = ath79_pll_ar934x_cpu_config(s->cpu_freq_hz,
                                                        ref_hz);
        s->pll_ddr_config = ath79_pll_ar934x_ddr_config(s->cpu_freq_hz,
                                                        ref_hz);
        break;
    case ATH79_SYSCTL_SOC_QCA956X:
        s->pll_cpu_config = ath79_pll_qca956x_cpu_config(1, 0);
        s->pll_cpu_config1 = ath79_pll_qca956x_config1_for_freq(
                                 s->cpu_freq_hz, ref_hz);
        s->pll_ddr_config = ath79_pll_qca956x_ddr_config(1, 0);
        s->pll_ddr_config1 = ath79_pll_qca956x_config1_for_freq(
                                 s->cpu_freq_hz, ref_hz);
        break;
    default:
        g_assert_not_reached();
    }

    memory_region_init_io(&s->reset_iomem, OBJECT(dev), &ath79_reset_ops,
                          s, "ath79-reset", 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->reset_iomem);

    memory_region_init_io(&s->pll_iomem, OBJECT(dev), &ath79_pll_ops,
                          s, "ath79-pll", 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->pll_iomem);

    memory_region_init_io(&s->ddr_iomem, OBJECT(dev), &ath79_ddr_ops,
                          s, "ath79-ddr", 4 * KiB);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->ddr_iomem);
}

static const Property ath79_sysctl_properties[] = {
    DEFINE_PROP_UINT32("soc", Ath79SysctlState, soc,
                       ATH79_SYSCTL_SOC_AR934X),
    DEFINE_PROP_UINT64("cpu-freq-hz", Ath79SysctlState, cpu_freq_hz, 0),
    DEFINE_PROP_UINT32("bootstrap", Ath79SysctlState, bootstrap, 0),
    DEFINE_PROP_UINT32("bootstrap-b0", Ath79SysctlState, bootstrap_b0, 0),
};

static void ath79_sysctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = ath79_sysctl_realize;
    device_class_set_props(dc, ath79_sysctl_properties);
}

static const TypeInfo ath79_sysctl_info = {
    .name          = TYPE_ATH79_SYSCTL,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Ath79SysctlState),
    .class_init    = ath79_sysctl_class_init,
};

static void ath79_sysctl_register(void)
{
    type_register_static(&ath79_sysctl_info);
}

type_init(ath79_sysctl_register)
