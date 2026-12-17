/*
 * EcoNet EN7523 SoC device.
 *
 * See en7523-soc.h.  The address map and the interrupt wiring mirror the
 * vendor device tree of the EN7523 family; the board only supplies DRAM,
 * the flash image and the switch port backends.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qlist.h"
#include "hw/char/serial-mm.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/gpio/econet_gpio.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/misc/econet_crypto.h"
#include "hw/misc/econet_i2c.h"
#include "hw/misc/unimp.h"
#include "hw/net/econet_switch.h"
#include "hw/ssi/econet_spi.h"
#include "hw/ssi/ssi.h"
#include "hw/usb/hcd-xhci-sysbus.h"
#include "system/block-backend.h"
#include "system/blockdev.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/system.h"
#include "en7523-soc.h"

/* SoC memory map */
#define EN7523_GIC_DIST_BASE    0x09000000
#define EN7523_GIC_REDIST_BASE  0x09080000
#define EN7523_GIC_NUM_SPI      256
#define EN7523_UART_BASE        0x1fbf0000
#define EN7523_UART_IRQ         18      /* SPI */
#define EN7523_UART_REGSHIFT    2       /* 32-bit registers */

#define EN7523_SPI_BASE         0x1fa10000
#define EN7523_SPI_NFI_BASE     (EN7523_SPI_BASE + 0x1000)
#define EN7523_SPI_ECC_BASE     (EN7523_SPI_BASE + 0x2000)
#define EN7523_SPI_IRQ          51      /* SPI */

/*
 * The flash is also mapped into the low address space; that window is what
 * the SFC auto mode serves on real silicon.
 */
#define EN7523_FLASH_BASE       0x00000000
#define EN7523_FLASH_SIZE       (32 * MiB)

#define EN7523_SCU_BASE         0x1fb00000
#define EN7523_SCU_SIZE         0x1000
#define EN7523_SCU_HIR          0x64    /* hardware ID register */
#define EN7523_HIR_EN7523       0x0c

#define EN7523_GPIO_BASE        0x1fbf0200
#define EN7523_I2C_BASE         0x1fbf8000
#define EN7523_FRAME_ENGINE_BASE 0x1fb50000
#define EN7523_CRYPTO_BASE      0x1fb70000
#define EN7523_CRYPTO_IRQ       44      /* SPI */
#define EN7523_XHCI_BASE        0x1fab0000
#define EN7523_XHCI_IRQ         33      /* SPI */
/* Frame-engine LAN QDMA interrupt groups 1..4 (DTS interrupts[0..3]). */
static const int en7523_fe_qdma_irq[4] = { 37, 55, 56, 57 };

/* Peripherals that are not modelled yet. */
#define EN7523_PERIPH_BASE      0x1a000000
#define EN7523_PERIPH_SIZE      0x06000000

/* Internal interrupt (INTID) numbers for the CPU generic timer and GIC. */
#define EN7523_INTID_MAINT        25
#define EN7523_INTID_TIMER_S_EL1  29
#define EN7523_INTID_TIMER_NS_EL1 30
#define EN7523_INTID_TIMER_VIRT   27
#define EN7523_INTID_TIMER_NS_EL2 26

/* CPU generic timer outputs, indexed by GTIMER_*. */
static const int en7523_timer_intid[4] = {
    EN7523_INTID_TIMER_NS_EL1,
    EN7523_INTID_TIMER_VIRT,
    EN7523_INTID_TIMER_NS_EL2,
    EN7523_INTID_TIMER_S_EL1,
};

/*
 * GIC input lines are laid out as [0..SPI-1] for SPIs followed by 32
 * lines per CPU for the internal interrupts, indexed by INTID.
 */
static qemu_irq en7523_gic_intid(DeviceState *gic, int cpu, int intid)
{
    return qdev_get_gpio_in(gic, EN7523_GIC_NUM_SPI + cpu * 32 + intid);
}

/* CPU generic timer line, routed to the GIC internal interrupt. */
static void en7523_soc_timer(void *opaque, int line, int level)
{
    En7523SocState *s = opaque;
    int cpu = line / ARRAY_SIZE(en7523_timer_intid);
    int timer = line % ARRAY_SIZE(en7523_timer_intid);

    qemu_set_irq(en7523_gic_intid(s->gic, cpu,
                                  en7523_timer_intid[timer]), level);
}

/* GIC maintenance interrupt line. */
static void en7523_soc_maint(void *opaque, int line, int level)
{
    En7523SocState *s = opaque;

    qemu_set_irq(en7523_gic_intid(s->gic, line, EN7523_INTID_MAINT), level);
}

static void en7523_create_gic(En7523SocState *s)
{
    DeviceState *gic = qdev_new(gicv3_class_name());
    QList *redist = qlist_new();

    qdev_prop_set_uint32(gic, "revision", 3);
    qdev_prop_set_uint32(gic, "num-cpu", s->num_cpus);
    qdev_prop_set_uint32(gic, "num-irq", EN7523_GIC_NUM_SPI + 32);
    qlist_append_int(redist, s->num_cpus);
    qdev_prop_set_array(gic, "redist-region-count", redist);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(gic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(gic), 0, EN7523_GIC_DIST_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(gic), 1, EN7523_GIC_REDIST_BASE);

    s->gic = gic;
}

DeviceState *en7523_soc_gic(En7523SocState *s)
{
    return s->gic;
}

static uint64_t en7523_scu_read(void *opaque, hwaddr offset, unsigned size)
{
    if (offset == EN7523_SCU_HIR) {
        return EN7523_HIR_EN7523 << 16;
    }
    return 0;
}

static void en7523_scu_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    /* SCU writes are accepted and ignored. */
}

static const MemoryRegionOps en7523_scu_ops = {
    .read = en7523_scu_read,
    .write = en7523_scu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void en7523_create_scu(En7523SocState *s)
{
    memory_region_init_io(&s->scu, OBJECT(s), &en7523_scu_ops, NULL,
                          "en7523.scu", EN7523_SCU_SIZE);
    memory_region_add_subregion(get_system_memory(), EN7523_SCU_BASE,
                                &s->scu);
}

/*
 * The frame-engine window hosts the MDIO command/status registers used to
 * reach the switch; the device also latches the MAC/IFC setup registers so
 * fe_core/ifc can probe.  The eight switch ports carry the eight panel ports
 * in chassis order: 1..4 are the 1G ports on the SoC GE PHYs (MDIO 9..12)
 * and 5..8 the 2.5G ports on the RTL8221B PHYs (MDIO 1..4).  Each one's host
 * backend comes from -M ...,portN=.
 */
static void en7523_create_switch(En7523SocState *s)
{
    DeviceState *dev = qdev_new(TYPE_ECONET_SWITCH);
    EconetSwitchState *sw = ECONET_SWITCH(dev);
    ArbatorNetEndpoint eps[ARBATOR_NET_MAX_PORTS];
    unsigned n_eps = 0;

    /*
     * Bind the backends before realize, like the MIPS arbator boards.  A
     * core port number equals the panel port number, so only the panel
     * ports get an endpoint; core port 0 is the local CPU port.
     */
    for (unsigned i = 1; i <= ECONET_PANEL_PORTS; i++) {
        eps[n_eps++] = (ArbatorNetEndpoint) {
            .kind = ARBATOR_NET_ENDPOINT_SWITCH,
            .core = &sw->core,
            .port = i,
        };
    }
    arbator_net_bind(s->net_ports, eps, n_eps, &error_fatal);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, EN7523_FRAME_ENGINE_BASE);

    /* LAN QDMA interrupt groups 1..4 (GIC SPI 37/55/56/57). */
    for (int i = 0; i < 4; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                           qdev_get_gpio_in(s->gic, en7523_fe_qdma_irq[i]));
    }
}

static void en7523_create_crypto(En7523SocState *s)
{
    DeviceState *dev = qdev_new(TYPE_ECONET_CRYPTO);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, EN7523_CRYPTO_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(s->gic, EN7523_CRYPTO_IRQ));
}

/*
 * The vendor glue driver maps only the first register window of the xHCI
 * node and then lets the generic xHCI platform driver take over.  One
 * interrupter matches the single IRQ line wired to the GIC.
 */
static void en7523_create_xhci(En7523SocState *s)
{
    DeviceState *dev = qdev_new(TYPE_XHCI_SYSBUS);

    qdev_prop_set_uint32(dev, "intrs", 1);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, EN7523_XHCI_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                       qdev_get_gpio_in(s->gic, EN7523_XHCI_IRQ));
}

static void en7523_create_uart(En7523SocState *s)
{
    serial_mm_init(get_system_memory(), EN7523_UART_BASE,
                   EN7523_UART_REGSHIFT,
                   qdev_get_gpio_in(s->gic, EN7523_UART_IRQ),
                   115200, serial_hd(0), DEVICE_LITTLE_ENDIAN);
}

static void en7523_create_i2c(En7523SocState *s)
{
    DeviceState *dev = qdev_new(TYPE_ECONET_I2C);

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, EN7523_I2C_BASE);
    s->i2c = dev;
}

/*
 * The SFC window also exposes the NFI DMA engine and its ECC block on the
 * two pages above it.  The NFI shares the SSI bus with the flash controller,
 * so it is part of the same device and is mapped through its extra MMIO
 * regions.
 */
static void en7523_create_spi(En7523SocState *s)
{
    DeviceState *spi = qdev_new(TYPE_ECONET_SPI);
    DeviceState *flash;
    BlockBackend *blk = NULL;
    SSIBus *bus;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(spi), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(spi), 0, EN7523_SPI_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(spi), 1, EN7523_SPI_NFI_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(spi), 2, EN7523_SPI_ECC_BASE);
    sysbus_connect_irq(SYS_BUS_DEVICE(spi), 0,
                       qdev_get_gpio_in(s->gic, EN7523_SPI_IRQ));

    bus = (SSIBus *)qdev_get_child_bus(spi, "ssi");
    flash = qdev_new(s->flash_model);
    if (s->flash_path) {
        blk = arbator_flash_attach(flash, "drive", s->flash_path,
                                   &error_fatal);

        /*
         * The chip and the low window below are fixed at 32 MiB, and the
         * window is mmap'ed from this image: a shorter file would make
         * guest accesses fault, a longer one would be truncated silently.
         */
        if (blk_getlength(blk) != EN7523_FLASH_SIZE) {
            error_report("en7523: flash image '%s' must be exactly %u MiB",
                         s->flash_path, (unsigned)(EN7523_FLASH_SIZE / MiB));
            exit(EXIT_FAILURE);
        }
    }
    ssi_realize_and_unref(flash, bus, &error_fatal);
    qdev_connect_gpio_out(spi, 0,
                          qdev_get_gpio_in_named(flash, SSI_GPIO_CS, 0));
}

/*
 * The driver copies flash contents through a 32 MiB window mapped at the
 * bottom of the address space; this also is the SFC auto-mode read path.
 */
static void en7523_map_flash_window(En7523SocState *s)
{
    if (!s->flash_path) {
        return;
    }

    memory_region_init_ram_from_file(&s->flash_window, OBJECT(s),
                                     "en7523.flash", EN7523_FLASH_SIZE, 0,
                                     RAM_SHARED, s->flash_path, 0,
                                     &error_fatal);
    memory_region_add_subregion(get_system_memory(), EN7523_FLASH_BASE,
                                &s->flash_window);
}

void en7523_soc_set_net_ports(En7523SocState *s, const ArbatorNetPorts *ports)
{
    s->net_ports = ports;
}

I2CBus *en7523_soc_i2c_bus(En7523SocState *s)
{
    return s->i2c ? (I2CBus *)qdev_get_child_bus(s->i2c, "i2c") : NULL;
}

static void en7523_soc_realize(DeviceState *dev, Error **errp)
{
    En7523SocState *s = EN7523_SOC(dev);

    if (s->num_cpus == 0 || s->num_cpus > EN7523_SOC_MAX_CPUS) {
        error_setg(errp, "en7523: num-cpus must be 1..%u",
                   EN7523_SOC_MAX_CPUS);
        return;
    }
    if (!s->net_ports) {
        error_setg(errp, "en7523: switch port backends were not attached");
        return;
    }
    if (s->flash_path && !s->flash_model) {
        error_setg(errp, "en7523: flash-model is required with a flash image");
        return;
    }

    en7523_create_gic(s);

    qdev_init_gpio_in_named(dev, en7523_soc_timer, "cpu-timer",
                            s->num_cpus * ARRAY_SIZE(en7523_timer_intid));
    qdev_init_gpio_in_named(dev, en7523_soc_maint, "cpu-maint", s->num_cpus);

    /*
     * Cover the peripherals without a model: the region is mapped at a low
     * priority, so the models below still win and any other access is
     * logged instead of silently returning zero.
     */
    create_unimplemented_device("en7523-unimplemented", EN7523_PERIPH_BASE,
                                EN7523_PERIPH_SIZE);
    en7523_create_scu(s);
    sysbus_create_simple(TYPE_ECONET_GPIO, EN7523_GPIO_BASE, NULL);
    en7523_create_i2c(s);
    en7523_create_switch(s);
    en7523_create_crypto(s);
    en7523_create_xhci(s);
    en7523_create_uart(s);
    en7523_create_spi(s);
    en7523_map_flash_window(s);
}

static const Property en7523_soc_properties[] = {
    DEFINE_PROP_STRING("flash", En7523SocState, flash_path),
    DEFINE_PROP_STRING("flash-model", En7523SocState, flash_model),
    DEFINE_PROP_UINT32("num-cpus", En7523SocState, num_cpus, 1),
};

static void en7523_soc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = en7523_soc_realize;
    device_class_set_props(dc, en7523_soc_properties);
    dc->user_creatable = false;
    dc->desc = "EcoNet EN7523 SoC";
}

static const TypeInfo en7523_soc_info = {
    .name          = TYPE_EN7523_SOC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(En7523SocState),
    .class_init    = en7523_soc_class_init,
};

static void en7523_soc_register_types(void)
{
    type_register_static(&en7523_soc_info);
}

type_init(en7523_soc_register_types)
