/*
 * EcoNet EN7523 EIP93 crypto block -- register stub.
 *
 * The vendor crypto_k.ko only probes the block: EIP93_Initialize() checks
 * the low byte of the revision register at 0x1fc (0x5d), programs the
 * initialisation vector registers in 0x100..0x33c and then starts the
 * descriptor engine.  The descriptor engine is NOT implemented here: the
 * model stores register writes, never consumes a descriptor, never reports
 * a done status and never raises the completion interrupt (DTS interrupt
 * 44).  Offload requests therefore stall inside the driver instead of being
 * completed with bogus data; the stub only exists so that the module
 * initialises and registers its algorithms instead of failing the probe.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_ECONET_CRYPTO_H
#define HW_MISC_ECONET_CRYPTO_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define ECONET_CRYPTO_MMIO_SIZE 0x804
#define ECONET_CRYPTO_REG_SIZE  4
#define ECONET_CRYPTO_NUM_REGS \
    (ECONET_CRYPTO_MMIO_SIZE / ECONET_CRYPTO_REG_SIZE)

#define ECONET_CRYPTO_REVISION       0x1fc
/* EIP93 revision the driver requires in the low byte of 0x1fc. */
#define ECONET_CRYPTO_REVISION_EIP93 0x5d

#define TYPE_ECONET_CRYPTO "econet-crypto"
OBJECT_DECLARE_SIMPLE_TYPE(EconetCryptoState, ECONET_CRYPTO)

struct EconetCryptoState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;
    uint32_t regs[ECONET_CRYPTO_NUM_REGS];
};

#endif /* HW_MISC_ECONET_CRYPTO_H */
