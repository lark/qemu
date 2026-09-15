/*
 * OCTEON MDIO/PHY model (cvmx_mdio).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/loader.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/cpus.h"
#include "system/memory.h"
#include "system/physmem.h"
#include "system/system.h"
#include "target/mips/cpu.h"
#include "target/mips/cpu-qom.h"
#include "hw/arbator/arbator-boot.h"
#include "hw/arbator/arbator-urm.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"


/*
 * Octeon MDIO (cvmx_mdio): MDIO0 at MIO+0x1800 and MDIO1 at MIO+0x1900, each
 * a 0x20-byte priority-1 subregion so accesses never reach the MIO catch-all.
 *
 *   MODE   @+0x00: phy bits[12:8], reg bits[4:0], bit16 = read-op
 *   DAT    @+0x08: write data
 *   STATUS @+0x10: bit17 busy (kept 0), bit16 data-valid, [15:0] read data
 *   +0x18       : vendor RMW scratch, absorbed
 *
 * phy 25 is the Broadcom 8214FC fabric PHY the firmware polls, phy 0 is the
 * RTL8370M switch (SMI indirect protocol, forwarded to rtl8370m_smi_*) and
 * other addresses read 0xffff.
 */
#define OCT_MIO_MDIO_SIZE  0x20ULL
#define OCT_MIO_MDIO_MODE_    0x00ULL
#define OCT_MIO_MDIO_DAT_     0x08ULL
#define OCT_MIO_MDIO_STATUS_  0x10ULL
#define OCT_MIO_MDIO_ALT_     0x18ULL

/* Clause-22 read.  phy 25 is the Broadcom 8214FC the firmware polls; phy 8/9
 * are the M60 combo ports, reported link-down (BMSR bit2=0) so the firmware
 * stays out of the unbounded SFP I2C probe. */
static uint16_t oct_mdio_phy_read(int phy, int reg)
{
    if (phy == 8 || phy == 9) {
        switch (reg) {
        case 0x00: return 0x1140;  /* BMCR: autoneg enable, no reset */
        case 0x01: return 0x7141;  /* BMSR: no link, 1000T/100T/F-HD capable */
        case 0x02: return 0x0143;  /* PHYID1 (Broadcom OUI LSW) */
        case 0x03: return 0x4368;  /* PHYID2 (BCM8214 model/rev) */
        case 0x04: return 0x01e1;  /* ANAR */
        case 0x05: return 0x0000;  /* ANLPAR: no remote link partner */
        default:   return 0x0000;
        }
    }
    if (phy != 25) {
        return 0xffff;
    }
    switch (reg) {
    case 0x00: return 0x1140;  /* BMCR: autoneg enable, no reset */
    case 0x01: return 0x796d;  /* BMSR: link up, 1G full, autoneg complete */
    case 0x02: return 0x0143;  /* PHYID1 (Broadcom OUI LSW) */
    case 0x03: return 0x4368;  /* PHYID2 (BCM8214 model/rev) */
    case 0x04: return 0x01e1;  /* ANAR */
    case 0x05: return 0x01e1;  /* ANLPAR */
    case 0x09: return 0x0100;  /* 1000BT CTRL: advertise 1G full */
    default:   return 0x0000;
    }
}

static uint64_t oct_mdio_read(void *opaque, hwaddr off, unsigned size)
{
    OcteonMdio *s = opaque;
    uint64_t *r;
    uint64_t ret = 0;

    switch (off & ~4ULL) {
    case OCT_MIO_MDIO_MODE_:    r = &s->mode; break;
    case OCT_MIO_MDIO_DAT_:     r = &s->dat; break;
    case OCT_MIO_MDIO_STATUS_:  r = &s->status; break;
    default:                    r = NULL; break;   /* ALT + off(0x18): read 0 */
    }
    if (r) {
        /* 64-bit register, big-endian: even offset = high 32, odd = low 32. */
        ret = size == 8 ? *r
                        : ((off & 4) ? (*r & 0xffffffffULL) : (*r >> 32));
    }
    return ret;
}

static void oct_mdio_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    OcteonMdio *s = opaque;
    uint64_t *r;
    bool low_is_written = false;

    switch (off & ~4ULL) {
    case OCT_MIO_MDIO_MODE_:    r = &s->mode; break;
    case OCT_MIO_MDIO_DAT_:     r = &s->dat; break;
    case OCT_MIO_MDIO_STATUS_:  r = &s->status; break;
    default:                    r = NULL; break;   /* off(0x18): absorb */
    }
    if (!r) {
        return;
    }
    if (size == 8) {
        *r = val;
    } else if (off & 4) {
        *r = (*r & 0xffffffff00000000ULL) | (val & 0xffffffffULL);
        low_is_written = true;
    } else {
        *r = (val << 32) | (*r & 0xffffffffULL);
    }

    /* Writing MODE completes the command: bit16 set is a read-op that fills
     * STATUS with the PHY data, otherwise the write is absorbed.  phy 0 drives
     * the RTL8370M SMI indirect protocol. */
    if (r == &s->mode && (size == 8 || low_is_written)) {
        uint64_t mode = s->mode;
        /* MODE: reg = bits[4:0], phy = bits[12:8]. */
        int phy = (mode >> 8) & 0x1f;
        int reg = mode & 0x1f;
        if (mode & (1ULL << 16)) {
            uint16_t d;
            if (phy == 0) {
                d = 0;
            } else {
                d = oct_mdio_phy_read(phy, reg);
            }
            s->status = (1ULL << 16) | d;   /* valid, busy(17)=0, data */
        } else {
            s->status = 0;
        }
    }
}

const MemoryRegionOps oct_mdio_ops = {
    .read = oct_mdio_read,
    .write = oct_mdio_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
};
