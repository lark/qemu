/*
 * OCTEON flash-kernel extraction (LZMA) and direct boot.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "elf.h"
#include "qemu/error-report.h"
#include "hw/core/boards.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/arbator/arbator-boot.h"
#include "arbator.h"
#include "arbator-internal.h"
#include "arbator-machine.h"
#include "octeon-internal.h"
#include CONFIG_DEVICES


/*
 * H3C MiniGR1B0 (M60) firmware compatibility.
 *
 * The vendor vmlinux carries a per-flash mutex around m25p80_write; on the
 * single-core TCG model the RX softirq re-enters it and never releases it, so
 * both lock/unlock calls are NOPed.  The SFP port-type table is forced to
 * non-SFP (zero) so the probe does not enter an unbounded I2C bit-bang.
 */
#define OCT_M60_VMLINUX_MIN_SIZE     0x2795f0u
#define OCT_M60_MUTEX_NOP_OFF_0      0x2795d4u
#define OCT_M60_MUTEX_NOP_OFF_1      0x2795ecu
#define OCT_M60_SFP_TABLE_PHYS       0x7efa19ULL
#define OCT_M60_SFP_TABLE_SIZE       0x14u

static bool oct_m60_compat(const ArbatorPlatformDesc *desc)
{
    return g_strcmp0(desc->name, "h3c-mini-m60") == 0;
}

static uint64_t oct_m60_sfp_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static void oct_m60_sfp_write(void *opaque, hwaddr off, uint64_t value,
                              unsigned size)
{
}

static const MemoryRegionOps oct_m60_sfp_ops = {
    .read = oct_m60_sfp_read,
    .write = oct_m60_sfp_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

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

    if (oct_m60_compat(desc) && vml_size > OCT_M60_VMLINUX_MIN_SIZE) {
        static const uint8_t mips_nop[4] = { 0, 0, 0, 0 };
        memcpy(vml + OCT_M60_MUTEX_NOP_OFF_0, mips_nop, 4);
        memcpy(vml + OCT_M60_MUTEX_NOP_OFF_1, mips_nop, 4);
    }

    uint64_t entry = 0, low = 0, high = 0;
    ssize_t sz = arbator_load_kernel_buffer(vml, vml_size,
                                            cpu_mips_kseg0_to_phys, NULL,
                                            EM_MIPS, ELFDATA2MSB,
                                            &entry, &low, &high);
    g_free(vml);
    bool ok = sz > 0;
    gchar *kname = g_strdup_printf("flash kernel via %s", ams->flash_image);
    if (!ok) {
        error_report("Octeon: flash kernel is not a loadable vmlinux ELF");
        g_free(kname);
        return false;
    }

    ams->loader.kernel_entry  = entry;
    ams->loader.kernel_loaded = true;
    if (oct_m60_compat(desc)) {
        memory_region_init_io(&octeon_soc.m60_sfp_table,
                              OBJECT(&ams->platform), &oct_m60_sfp_ops, NULL,
                              "octeon.m60-sfp-table", OCT_M60_SFP_TABLE_SIZE);
        memory_region_add_subregion_overlap(get_system_memory(),
                                            OCT_M60_SFP_TABLE_PHYS,
                                            &octeon_soc.m60_sfp_table,
                                            ARBATOR_PRIO_DEVICE);
    }

    /* Octeon kernel_entry is a unified BSP/hotplug entry: a2!=0 selects the
     * BSP init path; a2==0 enters the secondary-CPU spinlock. */
    ams->loader.fw_arg0 = 2;
    ams->loader.fw_arg2 = 1;
    uint64_t fdt_phys = 0;
    ams->loader.fw_arg3 =
        arbator_octeon_populate_bootinfo(high, machine->ram_size, ams->cmdline,
                                         desc, &fdt_phys);
    arbator_octeon_build_fdt(OCTEON_VALID_FDT_PHYS, fdt_phys);
    info_report("Octeon: booting kernel from flash (%s, entry=0x%" PRIx64
                " low=0x%" PRIx64 " high=0x%" PRIx64 ", %zd ELF bytes)",
                kname, entry, low, high, sz);
    g_free(kname);
    return true;
#else
    info_report("Octeon: direct kernel-from-flash needs liblzma (CONFIG_LZMA); "
                "falling back to the on-flash bootloader");
    return false;
#endif
}

