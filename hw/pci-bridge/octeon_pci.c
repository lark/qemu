/*
 * QEMU Cavium Octeon PCI host bridge model.
 *
 * Vendored from the Octeon III machine patch series by Kirill A. Korinsky,
 * decoupled from its machine scaffolding.  Provides a PCI host bridge with a
 * root bus and a PEXP IO window at 0x11f0000000000.  Unmodeled PEXP registers
 * read all-ones; writes are stored so read-modify-write cycles stay coherent.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "hw/core/resettable.h"
#include "hw/core/sysbus.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_host.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "system/memory.h"

#include "hw/arbator/octeon-csr.h"
#include "hw/pci-bridge/octeon_pci.h"

#define TYPE_OCTEON_PCI_HOST "octeon-pci-host"
OBJECT_DECLARE_TYPE(OcteonPCIHostState, OcteonPCIHostClass,
                    OCTEON_PCI_HOST)

/* H3C miniGR60 / Octeon CN63xx (Octeon II) PEXP window. */
#define OCTEON_PEXP_BASE  0x11f0000000000ULL
#define OCTEON_PEXP_SIZE  0x40000ULL

/* Root-bus address resources handed to the Linux PCI core. */
#define OCTEON_PCI_MEM_SIZE (1ULL << 32)
#define OCTEON_PCI_IO_SIZE  (1ULL << 32)

struct OcteonPCIHostState {
    PCIHostState parent_obj;
    MemoryRegion mem;
    MemoryRegion io;
    MemoryRegion pexp_io;
    GHashTable *pexp_regs;
};

struct OcteonPCIHostClass {
    PCIHostBridgeClass parent_class;
    ResettablePhases parent_phases;
};

/* ---- PEXP window ------------------------------------------------------ */

/* The H3C firmware reads these PEXP registers to decide the PCIe mode.  The
 * Octeon II PEXP_SLI_BIST_STATUS must read 0 for the BIST self-check to pass
 * (a leftovers latch: firmware expects a clean 0 here).  Everything else is
 * unmodeled and returns all-ones exactly like the catch-all, preserving the
 * steady endpoint-mode baseline. */
static bool octeon_pexp_modelled(uint64_t reg, uint64_t *value)
{
    if (reg == 0x11f0000010580ULL) {   /* CVMX_PEXP_SLI_BIST_STATUS */
        *value = 0;
        return true;
    }

    return false;
}

static uint64_t octeon_pexp_read(void *opaque, hwaddr addr, unsigned size)
{
    OcteonPCIHostState *host = OCTEON_PCI_HOST(opaque);
    uint64_t reg = OCTEON_PEXP_BASE + (addr & ~7ULL);
    uint64_t value;

    if (!octeon_pexp_modelled(reg, &value) &&
        !octeon_reg_lookup(host->pexp_regs, reg, &value)) {
        value = ~(uint64_t)0;
    }

    return octeon_read64(value, addr, size);
}

static void octeon_pexp_write(void *opaque, hwaddr addr,
                              uint64_t value, unsigned size)
{
    OcteonPCIHostState *host = OCTEON_PCI_HOST(opaque);
    uint64_t reg = OCTEON_PEXP_BASE + (addr & ~7ULL);
    uint64_t old;

    if (!octeon_reg_lookup(host->pexp_regs, reg, &old)) {
        old = 0;
    }

    octeon_reg_store(host->pexp_regs, reg,
                     octeon_write64(old, addr, value, size));
}

static const MemoryRegionOps octeon_pexp_ops = {
    .read = octeon_pexp_read,
    .write = octeon_pexp_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
};

/* ---- PCI host bridge -------------------------------------------------- */

static int octeon_pci_map_irq(PCIDevice *pci_dev, int irq_num)
{
    return 0;
}

static void octeon_pci_set_irq(void *opaque, int irq_num, int level)
{
    /* CIU INT_PRT3(PCI) routing is not modelled; PCI INTx is a no-op. */
}

static void octeon_pci_host_reset_hold(Object *obj, ResetType type)
{
    OcteonPCIHostState *host = OCTEON_PCI_HOST(obj);
    OcteonPCIHostClass *opc = OCTEON_PCI_HOST_GET_CLASS(obj);

    if (opc->parent_phases.hold) {
        opc->parent_phases.hold(obj, type);
    }

    g_hash_table_remove_all(host->pexp_regs);
}

static void octeon_pci_host_init(Object *obj)
{
    OcteonPCIHostState *host = OCTEON_PCI_HOST(obj);

    host->pexp_regs = g_hash_table_new_full(octeon_uint64_hash,
                                            octeon_uint64_equal,
                                            g_free, g_free);
}

static void octeon_pci_host_finalize(Object *obj)
{
    OcteonPCIHostState *host = OCTEON_PCI_HOST(obj);

    g_hash_table_destroy(host->pexp_regs);
}

static void octeon_pci_host_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    OcteonPCIHostClass *opc = OCTEON_PCI_HOST_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->fw_name = "pci";
    dc->user_creatable = false;
    resettable_class_set_parent_phases(rc, NULL,
                                       octeon_pci_host_reset_hold, NULL,
                                       &opc->parent_phases);
}

static const TypeInfo octeon_pci_host_info = {
    .name          = TYPE_OCTEON_PCI_HOST,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(OcteonPCIHostState),
    .instance_init = octeon_pci_host_init,
    .instance_finalize = octeon_pci_host_finalize,
    .class_size    = sizeof(OcteonPCIHostClass),
    .class_init    = octeon_pci_host_class_init,
};

static void octeon_pci_host_register_types(void)
{
    type_register_static(&octeon_pci_host_info);
}

type_init(octeon_pci_host_register_types)

void octeon_init_pci(void)
{
    DeviceState *dev;
    OcteonPCIHostState *host;
    PCIHostState *phb;

    dev = qdev_new(TYPE_OCTEON_PCI_HOST);
    host = OCTEON_PCI_HOST(dev);
    phb = PCI_HOST_BRIDGE(dev);

    memory_region_init(&host->mem, OBJECT(dev), "octeon.pci-mem",
                       OCTEON_PCI_MEM_SIZE);
    memory_region_init(&host->io, OBJECT(dev), "octeon.pci-io",
                       OCTEON_PCI_IO_SIZE);

    phb->bus = pci_root_bus_new(dev, "pci", &host->mem, &host->io,
                                0, TYPE_PCI_BUS);
    pci_bus_irqs(phb->bus, octeon_pci_set_irq, NULL, 1);
    pci_bus_map_irqs(phb->bus, octeon_pci_map_irq);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);

    /* PEXP IO window at the H3C (Octeon II) base.  Registered at priority 0:
     * the existing boot-frequency multiplier window (0x1e8) is kept above it
     * so the DDR-ref clock derivation is untouched. */
    memory_region_init_io(&host->pexp_io, OBJECT(dev), &octeon_pexp_ops,
                          host, "octeon.pexp", OCTEON_PEXP_SIZE);
    memory_region_add_subregion_overlap(get_system_memory(), OCTEON_PEXP_BASE,
                                        &host->pexp_io, 0);
}