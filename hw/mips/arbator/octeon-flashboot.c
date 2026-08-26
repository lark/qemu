/*
 * OCTEON flash-kernel extraction (LZMA) and direct boot.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "hw/core/boards.h"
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
#include CONFIG_DEVICES


/* Re-zero the M60 SFP port-type table after kernel init: the combo-port init
 * rewrites it to SFP(0x02) after the load-time patch, sending the probe into
 * an unbounded I2C bit-bang.  phys 0x7efa19 covers logical ports 9 and 10. */
static void oct_sfp_table_rezero(void *opaque)
{
    static const uint8_t zero[0x14] = { 0 };
    address_space_write(&address_space_memory, 0x7efa19ULL,
                        MEMTXATTRS_UNSPECIFIED, zero, sizeof zero);
    info_report("Octeon: M60 SFP port-type table re-zeroed after kernel init");
}

bool arbator_octeon_boot_kernel_from_flash(ArbatorMachineState *ams,
                                                  MachineState *machine,
                                                  const ArbatorPlatformDesc *desc)
{
#if defined(CONFIG_LZMA) && !defined(CONFIG_USER_ONLY)
    gsize fsz = 0;
    g_autofree char *fbuf = NULL;
    GError *gerr = NULL;

    if (!g_file_get_contents(ams->flash_image, &fbuf, &fsz, &gerr)) {
        error_report("Octeon: flash=%s unreadable: %s", ams->flash_image,
                     gerr ? gerr->message : "unknown");
        return false;
    }

    hwaddr kern_off = 0, kern_size = 0;
    bool have_part = false;
    for (int i = 0; i < desc->num_partitions; i++) {
        if (!g_strcmp0(desc->partitions[i].name, "kernel")) {
            kern_off = desc->partitions[i].offset;
            kern_size = desc->partitions[i].size;
            have_part = true;
            break;
        }
    }
    if (!have_part) {
        warn_report("Octeon: no 'kernel' flash partition; cannot boot the "
                    "flash kernel directly");
        return false;
    }
    if (kern_off + kern_size > fsz) {
        error_report("Octeon: 'kernel' partition [0x%" HWADDR_PRIx ", +0x%"
                     HWADDR_PRIx "] is past the end of flash (%" G_GSIZE_FORMAT
                     " bytes)", kern_off, kern_size, fsz);
        return false;
    }
    const uint8_t *kp = (const uint8_t *)fbuf + kern_off;
    size_t in_size = kern_size;

    /* Locate the LZMA-alone stream (the header length varies by board). */
    size_t stream_len = 0;
    const uint8_t *lz = arbator_lzma_stream(kp, in_size, &stream_len);
    if (!lz) {
        warn_report("Octeon: no LZMA kernel stream found in 'kernel' flash "
                    "partition; falling back to the on-flash bootloader");
        return false;
    }

    size_t vml_size = 0;
    uint8_t *vml = arbator_decompress_lzma(lz, stream_len, &vml_size);
    if (!vml) {
        error_report("Octeon: LZMA decode of the flash kernel failed");
        return false;
    }

    /* Sim workaround: the guest's per-flash mutex (m25p80_write, re-entered
     * from the RX softirq while already held) is never released on the
     * single-core TCG model, wedging every later frame.  The SPI model
     * serialises transactions, so NOP both lock/unlock calls here; drop this
     * once the guest stops re-entering m25p80_write from the softirq. */
    if (!g_strcmp0(desc->name, "h3c-mini-m60") && vml_size > 0x2795f0u) {
        static const uint8_t mips_nop[4] = { 0, 0, 0, 0 }; /* MIPS nop */
        memcpy(vml + 0x2795d4, mips_nop, 4);
        memcpy(vml + 0x2795ec, mips_nop, 4);
        info_report("Octeon: NOP'd m25p80_write flash mutex (sim workaround)");
    }

    uint64_t entry = 0, low = 0, high = 0;
    ssize_t sz = arbator_load_kernel_buffer(vml, vml_size,
                                            cpu_mips_kseg0_to_phys, NULL,
                                            &entry, &low, &high);
    g_free(vml);
    bool ok = sz > 0;
    gchar *kname = g_strdup_printf("flash kernel via %s", ams->flash_image);
    if (!ok) {
        error_report("Octeon: flash kernel is not a loadable vmlinux ELF");
        g_free(kname);
        return false;
    }

    arbator_loaderparams.kernel_entry  = entry;
    arbator_loaderparams.kernel_loaded = true;
    /* M60 SFP probe quieting: vmlinux .data at phys 0x7efa19 is the port-type
     * table (0x00 = non-SFP) consulted by Hal_SfpIsExist/Hal_SfpIsLos before
     * the bit-bang I2C probe.  Zero it at load and again after kernel init,
     * because the firmware's combo-port init rewrites it to 0x02 (SFP). */
    static const uint8_t sfp_non[0x14] = { 0 };
    address_space_write(&address_space_memory, 0x7efa19ULL,
                        MEMTXATTRS_UNSPECIFIED, sfp_non, sizeof sfp_non);
    info_report("Octeon: M60 SFP port-type table zeroed at load (ports 9/10)");
    QEMUTimer *sfp_t = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                    oct_sfp_table_rezero, NULL);
    timer_mod(sfp_t, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                     6ULL * NANOSECONDS_PER_SECOND);

    /* Octeon kernel_entry is a unified BSP/hotplug entry: a2!=0 selects the
     * BSP init path; a2==0 enters the secondary-CPU spinlock. */
    arbator_loaderparams.fw_arg0 = 2;
    arbator_loaderparams.fw_arg2 = 1;
    uint64_t fdt_phys = 0;
    arbator_loaderparams.fw_arg3 =
        arbator_octeon_populate_bootinfo(high, machine->ram_size, ams->cmdline,
                                         &fdt_phys);
    /* Relocate the embedded FDT, inject the SPI controller node and hand
     * fdt_phys to the kernel via CBI_FDT_ADDR_OFF. */
    arbator_octeon_build_fdt(OCTEON_VALID_FDT_PHYS, fdt_phys);
    info_report("Octeon: booting vendor kernel directly from flash (%s, "
                "entry=0x%" PRIx64 " low=0x%" PRIx64 " high=0x%" PRIx64
                ", %zd ELF bytes)", kname, entry, low, high, sz);
    g_free(kname);
    return true;
#else
    info_report("Octeon: direct kernel-from-flash needs liblzma (CONFIG_LZMA); "
                "falling back to the on-flash bootloader");
    return false;
#endif
}

