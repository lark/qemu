/*
 * QEMU Cavium Octeon PCI host bridge model.
 *
 * Vendored from the Octeon III machine patch series by Kirill A. Korinsky,
 * decoupled from its machine scaffolding.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PCI_BRIDGE_OCTEON_PCI_H
#define HW_PCI_BRIDGE_OCTEON_PCI_H

void octeon_init_pci(void);

#endif