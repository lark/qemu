/*
 * Octeon CN61xx/CN71xx network model -- QOM interface
 *
 * TYPE_OCTEON_ETH is a SysBus device encapsulating the whole guest-facing NIC
 * data plane (the h3c-mini-m60 board's agl0 / guest eth0):
 *
 *   - GMX / AGL CSR windows (MIO offsets below; the kernel cvm_oct SGMII
 *     helpers poll them during link bring-up).
 *   - FPA1 NCB DID-space free-pool allocator (pool0 packet buffers, pool1
 *     WQEs), POW work-queue with the workq15 CIU interrupt, PKO doorbell
 *     TX engine.
 *   - The host backend NIC "octeon-agl" that carries guest TX/RX.
 *
 * The GMX/AGL windows are exposed as one container region ('octeon-eth-mio')
 * that the platform maps at offset 0 of its MIO window (priority 1); the
 * FPA/POW/PKO DID windows are registered straight into system memory at
 * their fixed SoC physical bases.  octeon_eth_init() is the platform's
 * one-call instantiation helper.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_OCTEON_ETH_H
#define HW_NET_OCTEON_ETH_H

#include "hw/core/sysbus.h"
#include "system/memory.h"

#define TYPE_OCTEON_ETH "octeon-eth"
OBJECT_DECLARE_TYPE(OcteonEthState, OcteonEthClass, OCTEON_ETH)

/* MIO-window offsets of the GMX CSR blocks and the AGL block. */
#define OCTEON_ETH_GMX_PRT_OFF   0x08000000ULL
#define OCTEON_ETH_GMX0_OFF      0xb0000000ULL
#define OCTEON_ETH_AGL_OFF       0xe0000000ULL

/* POW work-queue group the H3C AGL driver binds to (workq15).  The platform
 * encodes it into the ioBDMA get-work response (grp<<48 | WQE phys). */
#define OCTEON_ETH_POW_RX_GRP    15

/* Instantiate the device and map its MIO container into @mio (NULL: skip the
 * GMX/AGL windows).  Returns the new instance. */
OcteonEthState *octeon_eth_init(MemoryRegion *mio);

/* POW work-queue API used by the platform's ioBDMA get-work path. */
bool octeon_eth_pow_pending(OcteonEthState *s);
uint64_t octeon_eth_pow_pop(OcteonEthState *s);

/* Pool0 free-buffer deficit (the driver's refill-counter synthesis). */
uint64_t octeon_eth_rx_refill_cnt(OcteonEthState *s);

/* Reassign the PKO command-buffer base (populate_bootinfo). */
void octeon_eth_set_pko_cmd_base(OcteonEthState *s, hwaddr base);

#endif /* HW_NET_OCTEON_ETH_H */
