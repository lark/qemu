/*
 * Arbator platform: OCTEON boot descriptor, bootinfo and FDT setup; builds the
 * boot chain (bootmem, bootinfo, descriptor, FDT) the SDK kernel expects.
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
#include "hw/ssi/octeon_spi.h"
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
#include <libfdt.h>


/* L2-as-RAM (CAR) window, win1 = phys 0x01000000: the mask BootROM stages the
 * bootloader here; it overlays 1MB of DDR until firmware returns L2 to cache. */

/* L2 scratch for the early stack of the stage-1 stub (its kseg2 alias maps here
 * by physaddr, see octeon.c "Early-boot L2 scratch"). */
#define OCTEON_L2SCRATCH_BASE 0x1ff00000ULL

/* Bytes the mask BootROM copies from flash[0..LOADER_SIZE) into the CAR window
 * on every reset (matches the extracted bootloader.bin). */
#define OCTEON_BOOTROM_LOADER_SIZE 0xE0000u

/* Staging lives in TYPE_OCTEON_SPI: its reset runs after the m25p80 child is
 * held, so flash reads are valid; the machine only sets the stage-* props. */

/* Minimal boot-descriptor chain: fw_arg3 -> octeon_boot_descriptor, whose
 * cvmx_desc_vaddr (0x188) -> cvmx_bootinfo -> phy_mem_desc_addr (0x3c) ->
 * cvmx_bootmem_desc, all placed just above the kernel image. */
#define OCTEON_BOOTINFO_PHYS   0xa000000ULL   /* above kernel BSS */
#define OCTEON_BOOTINFO_SIZE   0x3000ULL      /* 12KB for the three structs */

/* octeon_boot_descriptor offsets (BE, Cavium SDK): prom_init() reads argc via
 * lw desc[+0x3c] and argv via lwu desc[+0x40 + 4*i] (physical pointers). */
#define OBD_CVMX_DESC_VADDR_OFF   0x188
/* argc must be at +0x3c, not +0x38, or the argv loop sees 0 and arcs_cmdline
 * stays empty. */
#define OBD_ARGC_OFF              0x3c
#define OBD_ARGV_OFF              0x40
/* fw_arg3/bootstrap ptr is the descriptor; octeon_get_boot_coremask() reads
 * coremask from *(cvmx_bootinfo_ptr)+0x144. */
#define OBD_COREMASK_OFF          0x144
#define CBI_MAJOR_VERSION_OFF     0x00
#define CBI_MINOR_VERSION_OFF      0x04
#define CBI_DESC_VADDR_OFF         0x20
#define CBI_EXC_BASE_OFF           0x28
#define CBI_FLAGS_OFF              0x30
#define CBI_CORE_MASK_OFF          0x34
#define CBI_DRAM_SIZE_OFF          0x38
#define CBI_PHY_MEM_DESC_OFF       0x3c
#define CBI_ECLOCK_HZ_OFF          0x44
#define CBI_DCLOCK_HZ_OFF          0x48
#define CBI_BOARD_TYPE_OFF          0x50

/* phys 0x8383e0 is the valid __dtb_octeon_3xxx header inside vmlinux .init.data
 * (file off 0x7393e0 + LOAD delta 0xFF000); 0x8373e0 panics "Corrupt Device
 * Tree".  device_tree_init then takes the fdt_addr path and unflattens it. */

/* Injected FDT buffer: 64KB in the reserved hole is enough for fdt_open_into()
 * to expand the ~0x2D51-byte source, and stays out of the bootmem free list. */
#define OCTEON_NEW_FDT_SIZE        0x10000ULL

/* cvmx_bootmem_desc_t offsets (cvmx-bootmem.h): the allocator walks the free
 * list via head_addr; block header = {+0x00 next_block_addr, +0x08 size}. */
#define BMD_LOCK_OFF            0x00   /* u32 lock   */
#define BMD_FLAGS_OFF           0x04   /* u32 flags  */
#define BMD_HEAD_ADDR_OFF       0x08   /* u64 head_addr (phys of 1st free block) */
#define BMD_MAJOR_VERSION_OFF   0x10   /* u32 major_version (kernel wants 3) */
#define BMD_MINOR_VERSION_OFF   0x14   /* u32 minor_version */
#define BMD_APP_DATA_ADDR_OFF   0x18   /* u64 app_data_addr */
#define BMD_APP_DATA_SIZE_OFF   0x20   /* u64 app_data_size */
#define BMD_NAMED_NUM_OFF       0x28   /* u32 named_block_num_blocks */
#define BMD_NAMED_NAME_LEN_OFF  0x2c   /* u32 named_block_name_len */
#define BMD_NAMED_ARRAY_OFF     0x30   /* u64 named_block_array_addr */

/* Named-block table (0x90 bytes: +0 base, +8 size, +0x10 name[128]); with 0
 * blocks every named alloc returns -1 and the resource init deadlocks. */
#define BMD_NAMED_BLOCKS        32
#define BMD_NAMED_NAME_LEN      128
#define BMD_NAMED_ENTRY_SIZE    0x90

#define BLK_NEXT_OFF            0x00   /* u64 next_block_addr */
#define BLK_SIZE_OFF            0x08   /* u64 size */

/* CFE-style UART clock fixup: clock-frequency = 0 makes
 * serial8250_register_8250_port() fail with -EINVAL, so dw-apb-uart never probes
 * and console=ttyS0 is silent.  The value cell is patched in place. */
#define OCTEON_MIO_UART_CLK   50000000ULL   /* MIO UART clock, Hz (CFE would report) */

static unsigned arbator_octeon_dtb_patch_uart_clk(uint8_t *fdt, size_t fdt_len)
{
    /* Rewrite clock-frequency on each serial@118000000xxx node, in place on the
     * big-endian buffer; independent of rom_reset ordering. */
    uint32_t total        = ldl_be_p(fdt + 0x04);
    uint32_t struct_off   = ldl_be_p(fdt + 0x08);
    uint32_t strings_off  = ldl_be_p(fdt + 0x0c);
    uint32_t size_struct  = ldl_be_p(fdt + 0x24);

    if (total < 0x28 || total > fdt_len ||
        struct_off + size_struct > total) {
        return 0;
    }

    const uint8_t *strings = fdt + strings_off;
    uint32_t p = struct_off;
    const uint32_t end = struct_off + size_struct;
    bool node_is_uart = false;
    unsigned patched = 0;

    while (p + 4 <= end) {
        uint32_t tok = ldl_be_p(fdt + p);
        switch (tok) {
        case 0x1: {                                   /* FDT_BEGIN_NODE */
            uint32_t q = p + 4;
            while (q < end && fdt[q] != 0) {
                q++;
            }
            /* The three MIO uart nodes are the only serial@118000000xxx names. */
            node_is_uart = (q >= p + 4 + 13 &&
                            memcmp(fdt + p + 4, "serial@118000000", 16) == 0);
            p = (q + 1 + 3) & ~3;                     /* skip name + NUL, align */
            break;
        }
        case 0x3: {                                   /* FDT_PROP */
            uint32_t len      = ldl_be_p(fdt + p + 4);
            uint32_t nameoff  = ldl_be_p(fdt + p + 8);
            uint32_t data     = p + 12;
            if (node_is_uart && len == 4 &&
                strcmp((const char *)(strings + nameoff), "clock-frequency") == 0) {
                stl_be_p(fdt + data, OCTEON_MIO_UART_CLK);
                patched++;
            }
            p = (data + len + 3) & ~3;                 /* skip data, align */
            break;
        }
        case 0x2:                                     /* FDT_END_NODE */
            node_is_uart = false;
            p += 4;
            break;
        case 0x4:                                     /* FDT_NOP */
            p += 4;
            break;
        default:                                      /* FDT_END(9) etc */
            goto done;
        }
    }
done:
    return patched;
}

static int octeon_fdt_setprop(void *fdt, int node, const char *name,
                              const void *val, int len)
{
    int rc = fdt_setprop(fdt, node, name, val, len);

    if (rc < 0) {
        warn_report("Octeon: cannot set FDT property %s (%d)", name, rc);
    }
    return rc;
}

static int octeon_fdt_setprop_string(void *fdt, int node, const char *name,
                                     const char *val)
{
    return octeon_fdt_setprop(fdt, node, name, val, strlen(val) + 1);
}

static int octeon_fdt_setprop_cell(void *fdt, int node, const char *name,
                                   uint32_t val)
{
    fdt32_t v = cpu_to_be32(val);

    return octeon_fdt_setprop(fdt, node, name, &v, sizeof(v));
}

/* Relocate __dtb_octeon_3xxx to dst_phys (kept out of the bootmem free list),
 * patch the UART clocks and add the spi@1070000001000 controller node. */
int arbator_octeon_build_fdt(hwaddr src_phys, hwaddr dst_phys)
{
    uint8_t *src = rom_ptr(src_phys, 4);
    if (!src || src[0] != 0xd0 || src[1] != 0x0d ||
        src[2] != 0xfe || src[3] != 0xed) {
        warn_report("Octeon: cannot inject SPI DT node: no FDT ROM blob "
                    "@0x%" HWADDR_PRIx, src_phys);
        return -1;
    }

    g_autofree uint8_t *out = g_malloc0(OCTEON_NEW_FDT_SIZE);
    int rc = fdt_open_into(src, out, OCTEON_NEW_FDT_SIZE);
    if (rc < 0) {
        error_report("Octeon: fdt_open_into(fdtsize=%zu) failed (%d)",
                     (size_t)OCTEON_NEW_FDT_SIZE, rc);
        return rc;
    }

    /* The kernel reads the relocated copy, so patch it here; the ROM blob stays pristine. */
    unsigned patched =
        arbator_octeon_dtb_patch_uart_clk(out, OCTEON_NEW_FDT_SIZE);

    int soc = fdt_path_offset(out, "/soc@0");
    if (soc < 0) {
        soc = fdt_path_offset(out, "/");
    }
    if (soc < 0) {
        warn_report("Octeon: no soc node to attach spi@1070000001000 (%d)", soc);
        return soc;
    }

    int spi = fdt_add_subnode(out, soc, "spi@1070000001000");
    if (spi < 0) {
        warn_report("Octeon: fdt_add_subnode spi@1070000001000 failed (%d)", spi);
        return spi;
    }
    if (octeon_fdt_setprop_string(out, spi, "compatible",
                                  "cavium,octeon-3010-spi") < 0 ||
        octeon_fdt_setprop_cell(out, spi, "#address-cells", 1) < 0 ||
        octeon_fdt_setprop_cell(out, spi, "#size-cells", 0) < 0) {
        return -1;
    }
    {
        /* reg is 2 address-cells + 2 size-cells under soc@0. */
        uint32_t reg[4];
        reg[0] = cpu_to_be32(0x00010700u);                 /* addr hi */
        reg[1] = cpu_to_be32(0x00001000u);                 /* addr lo */
        reg[2] = cpu_to_be32(0x00000000u);                 /* size hi */
        reg[3] = cpu_to_be32(OCTEON_SPI_MMIO_SIZE);        /* size lo */
        if (octeon_fdt_setprop(out, spi, "reg", reg, sizeof(reg)) < 0) {
            return -1;
        }
    }

    /* No SPI-NOR child: the board registers the boot flash at CS0 and it becomes
     * the mtdparts= root device; the single m25p80 is wired to CS0 only. */

    /* The stock FDT only has pip interface@0/1; the H3C AGL path (interface 4,
     * five RGMII ports) needs its own node to create agl0..agl4. */
    int pip = fdt_path_offset(out, "/soc@0/pip@11800a0000000");
    if (pip < 0) {
        warn_report("Octeon: no pip@11800a0000000 node (%d)", pip);
        return pip;
    }
    int agl = fdt_add_subnode(out, pip, "interface@4");
    if (agl < 0) {
        warn_report("Octeon: fdt_add_subnode interface@4 failed (%d)", agl);
        return agl;
    }
    if (octeon_fdt_setprop_string(out, agl, "compatible",
                                  "cavium,octeon-3860-pip-interface") < 0 ||
        octeon_fdt_setprop_cell(out, agl, "#address-cells", 1) < 0 ||
        octeon_fdt_setprop_cell(out, agl, "#size-cells", 0) < 0 ||
        octeon_fdt_setprop_cell(out, agl, "reg", 4) < 0) {
        return -1;
    }
    {
        int np = 5;  /* agl0..agl4 -> eth0..eth4 (M60 five RGMII ports) */
        for (int p = 0; p < np; p++) {
            char name[32];
            snprintf(name, sizeof(name), "ethernet@%x", p);
            int port = fdt_add_subnode(out, agl, name);
            if (port < 0) {
                warn_report("Octeon: fdt_add_subnode %s failed (%d)", name, port);
                return port;
            }
            if (octeon_fdt_setprop_string(out, port, "compatible",
                                          "cavium,octeon-3860-pip-port") < 0 ||
                octeon_fdt_setprop_cell(out, port, "reg", p) < 0) {
                return -1;
            }
        }
    }

    arbator_boot_write(dst_phys, out, OCTEON_NEW_FDT_SIZE);
    info_report("Octeon: FDT 0x%" HWADDR_PRIx " -> 0x%" HWADDR_PRIx
                ": %u uart clk patched, spi@1070000001000 injected "
                "(no nor-flash child; board CS0 flash provides MTD)",
                src_phys, dst_phys, patched);
    return 0;
}

uint64_t arbator_octeon_populate_bootinfo(uint64_t kernel_high_phys,
                                                 uint64_t ram_size,
                                                 const char *kernel_cmdline,
                                                 uint64_t *fdt_phys_out)
{
    /* Place the three structures above the kernel image (ends at kernel_high_phys), 4KB-aligned. */
    uint64_t base = OCTEON_BOOTINFO_PHYS;
    if (base < kernel_high_phys + 0x10000ULL) {
        base = (kernel_high_phys + 0xffffULL) & ~0xffffULL;
        base += 0x10000ULL;
    }
    uint64_t bootmem_phys   = base;
    uint64_t bootinfo_phys  = base + 0x1000ULL;
    uint64_t desc_phys      = base + 0x2000ULL;
    uint64_t desc_kseg0     = 0xffffffff80000000ULL + desc_phys;
    uint64_t named_phys     = base + 0x3000ULL;      /* named-block table */
    uint64_t desc_end       = named_phys +
                              (uint64_t)BMD_NAMED_BLOCKS * BMD_NAMED_ENTRY_SIZE;
    /* Relocated FDT (with the injected SPI node) goes after the descriptor chain,
     * outside the free list so cvmx_bootmem never hands it out. */
    uint64_t fdt_phys       = desc_end;
    uint64_t fdt_end        = fdt_phys + OCTEON_NEW_FDT_SIZE;
    uint64_t boot_chain_end = fdt_end;
    uint8_t  zero_page[0x1000] = { 0 };

    if (fdt_phys_out) {
        *fdt_phys_out = fdt_phys;
    }

    /* Zero the area first (RAM is already zero, but be defensive). */
    for (uint64_t a = base; a < boot_chain_end; a += sizeof(zero_page)) {
        arbator_boot_write(a, zero_page, sizeof(zero_page));
    }

    /* cvmx_bootmem_desc: a real descriptor so cvmx_bootmem_phy_alloc() can carve the
     * free list; major_version must be 3 or __cvmx_bootmem_check_version rejects it. */
    uint8_t bmd[0x1000] = { 0 };
    stl_be_p(bmd + BMD_LOCK_OFF,          0);
    stl_be_p(bmd + BMD_FLAGS_OFF,         0);
    stq_be_p(bmd + BMD_HEAD_ADDR_OFF,     0);  /* patched below */
    stl_be_p(bmd + BMD_MAJOR_VERSION_OFF, 3);
    stl_be_p(bmd + BMD_MINOR_VERSION_OFF, 0);
    stq_be_p(bmd + BMD_APP_DATA_ADDR_OFF, 0);
    stq_be_p(bmd + BMD_APP_DATA_SIZE_OFF, 0);
    stl_be_p(bmd + BMD_NAMED_NUM_OFF,     BMD_NAMED_BLOCKS);
    stl_be_p(bmd + BMD_NAMED_NAME_LEN_OFF, BMD_NAMED_NAME_LEN);
    stq_be_p(bmd + BMD_NAMED_ARRAY_OFF,   named_phys);

    /* Free list mirrors CFE: ascending block_header_t list (next=0 ends) over DRAM
     * outside the kernel image and the low reserved area, 1MB-aligned so each fits
     * plat_mem_setup()'s 4MB chunks; the image must stay out or BSS zero hits it. */
    uint64_t kern_align = (kernel_high_phys + 0xfffffULL) & ~0xfffffULL;
    uint64_t blk2_base, blk2_size, blk2_end;
    uint64_t blk3_base, blk3_size;
    uint64_t head = 0;

    /* Pre-registered "cvmx_cmd_queues" named block, as CFE leaves it: the driver's
     * find_named_block() fallback scans only this table.  Carved off blk2. */
    uint64_t    cmdqueue_phys = 0;
    const uint64_t cmdqueue_size = 0x9000;

    /* Block 2: [kern_align, cmdqueue_phys | desc chain base) - above kernel. */
    if (base > kern_align + cmdqueue_size) {
        cmdqueue_phys = base - cmdqueue_size;
    }
    blk2_base = kern_align;
    blk2_end  = cmdqueue_phys ? cmdqueue_phys : base;
    blk2_size = (blk2_end > kern_align) ? (blk2_end - kern_align) : 0;
    blk3_base = fdt_end;
    /* FPA pools start empty and are fed only by the guest's own pushes
     * (cvm_oct_fill_hw_skbuff -> __alloc_skb -> FPA1 DID store). */
    blk3_size = (blk3_base < ram_size) ? (ram_size - blk3_base) : 0;

    /* Write the block headers (each in the memory it describes). */
    if (blk2_size > 0) {
        uint8_t h[16] = { 0 };
        stq_be_p(h + BLK_NEXT_OFF, blk3_size ? blk3_base : 0);
        stq_be_p(h + BLK_SIZE_OFF, blk2_size);
        arbator_boot_write(blk2_base, h, sizeof(h));
        head = blk2_base;
    }
    if (blk3_size > 0) {
        uint8_t h[16] = { 0 };
        stq_be_p(h + BLK_NEXT_OFF, 0);
        stq_be_p(h + BLK_SIZE_OFF, blk3_size);
        arbator_boot_write(blk3_base, h, sizeof(h));
        if (!head) { head = blk3_base; }
    }
    stq_be_p(bmd + BMD_HEAD_ADDR_OFF, head);
    arbator_boot_write(bootmem_phys, bmd, sizeof(bmd));

    /* Entry 0 of the named table: the driver's fallback find_named_block() copies
     * it and ORs CKSEG0/XKPHYS into base_addr@+0, so the kernel finds an existing
     * block instead of "Unable to allocate initial buffer.". */
    if (cmdqueue_phys) {
        static const char cmdqueue_name[] = "cvmx_cmd_queues";
        uint8_t ne[0x100] = { 0 };
        stq_be_p(ne + 0x00, cmdqueue_phys);       /* base_addr */
        stq_be_p(ne + 0x08, cmdqueue_size);       /* block_size */
        memcpy(ne + 0x10, cmdqueue_name, sizeof(cmdqueue_name));
        arbator_boot_write(named_phys, ne, sizeof(ne));
        info_report("Octeon: pre-register named block \"%s\" base=0x%" PRIx64
                    " size=0x%" PRIx64 " @table 0x%" PRIx64,
                    cmdqueue_name, cmdqueue_phys, cmdqueue_size, named_phys);
    }
    info_report("Octeon: cvmx_bootmem desc@0x%" PRIx64
                " head_addr=0x%" PRIx64
                " free=[0x%" PRIx64 "+0x%" PRIx64
                ", 0x%" PRIx64 "+0x%" PRIx64 "]",
                bootmem_phys, head,
                blk2_size ? blk2_base : 0, blk2_size,
                blk3_size ? blk3_base : 0, blk3_size);

    /* cvmx_bootinfo: fields the kernel reads during early boot (BE, Cavium layout). */
    uint8_t bi[0x1000] = { 0 };
    /* major_version = 1, minor_version = 3 (CVMX_BOOTINFO_MAJ/MIN_VER). */
    stl_be_p(bi + CBI_MAJOR_VERSION_OFF, 1);
    stl_be_p(bi + CBI_MINOR_VERSION_OFF, 3);
    /* desc_vaddr = phys of cvmx_bootmem_desc (kernel will cvmx_phys_to_ptr). */
    stq_be_p(bi + CBI_DESC_VADDR_OFF,    bootmem_phys);
    /* exception_base_addr = 0x80000000 (default MIPS exception base). */
    stl_be_p(bi + CBI_EXC_BASE_OFF,      0x80000000);
    /* flags = 0 (no special boot flags). */
    stl_be_p(bi + CBI_FLAGS_OFF,         0);
    MachineState *octeonsmp_machine = MACHINE(qdev_get_machine());
    /* core_mask: report CPU0+CPU1 so SMP bring-up marks CPU1 present/possible;
     * follows -smp so a single-core run stays single-core. */
    stl_be_p(bi + CBI_CORE_MASK_OFF,
             octeonsmp_machine->smp.cpus > 1 ? 3 : 1);
    /* dram_size = effective DRAM size in MB (matches our RAM region). */
    stl_be_p(bi + CBI_DRAM_SIZE_OFF,  (uint32_t)(ram_size / MiB));
    /* phy_mem_desc_addr = phys of cvmx_bootmem_desc. */
    stl_be_p(bi + CBI_PHY_MEM_DESC_OFF,  (uint32_t)bootmem_phys);
    /* eclock_hz must equal the modelled CvmCount rate (100MHz) or guest time runs
     * 8x slow; dclock_hz stays 800MHz as the DDR domain is separate. */
    stl_be_p(bi + CBI_ECLOCK_HZ_OFF,     100000000);
    stl_be_p(bi + CBI_DCLOCK_HZ_OFF,     800000000);
    /* board_type = CVMX_BOARD_TYPE_GENERIC (28). */
    stq_be_p(bi + CBI_BOARD_TYPE_OFF,    28);  /* sth_be would be better */
    /* fdt_addr: the valid relocated FDT, so device_tree_init unflattens a DT that
     * enumerates serial@1180000000800 and spi@1070000001000. */
    stq_be_p(bi + CBI_FDT_ADDR_OFF,      fdt_phys);
    arbator_boot_write(bootinfo_phys, bi, sizeof(bi));

    /* octeon_boot_descriptor: cvmx_desc_vaddr (+0x188) -> cvmx_bootinfo; argc/+argv
     * (+0x3c/+0x40, physical pointers) live past the struct fields in this page. */
    /* Start from the caller's cmdline (or a default); the H3C
     * init2_boot_kernel_arg parses kernel_arg_ver via strstr and bails with
     * "Error uboot input parm:err=0,support=2" unless it equals 2. */
    const char *cmd = NULL;
    if (kernel_cmdline && kernel_cmdline[0]) {
        cmd = kernel_cmdline;
    } else {
        cmd = "loglevel=3 console=ttyS0,115200 "
              "root=/dev/mtdblock7 rootfstype=squashfs";
    }
    g_autofree char *cmdline = NULL;
    if (strstr(cmd, "kernel_arg_ver=")) {
        cmdline = g_strdup(cmd);
    } else {
        cmdline = g_strdup_printf("%s kernel_arg_ver=2", cmd);
    }
    /* H3C factory-info fields: analyze_kernel_arg() fills the globals
     * print_hard_version reads, so /etc/rc takes the M60 main branch. */
    if (!strstr(cmdline, "productname=")) {
        /* productname is also the /etc/config/<name> segment of the prepare_cfgfile
         * symlink, so it must be exactly "M60"; versions go in HW_VER/HW_BOT_VER. */
        g_autofree char *old = cmdline;
        cmdline = g_strdup_printf(
            "%s productname=M60 "
            "HW_VER=MiniGR1B0V100D012 HW_BOT_VER=MiniGR1B0V100R010 "
            "MAC_ADDR=0c:1d:c0:00:11:22",
            cmdline);
    }
    /* Two channels as U-Boot emits: bootargs (the mtdparts table, the only place
     * "kernel-rootfs" appears) comes last, since divide_kernel_rootfs() truncates
     * the cmdline at the last comma before that needle; missing -> root "(null)". */
    const char *bootargs =
        strstr(cmd, "kernel-rootfs")
        ? NULL
        : "mtdparts=s25fl010:384k(boot0),256k(boot),64k(manu-data),64k(ART),"
          "64k(exp-save),64k(boot-ker-com),13440k(kernel-rootfs),2048k(jffs2),"
          "16384k(tail)";
    uint8_t obd[0x1000] = { 0 };
    stq_be_p(obd + OBD_CVMX_DESC_VADDR_OFF, bootinfo_phys);
    /* The guest reads coremask from descriptor+0x144 (cvmx_bootinfo_ptr = descriptor). */
    stl_be_p(obd + OBD_COREMASK_OFF,
             octeonsmp_machine->smp.cpus > 1 ? 3 : 1);

    uint32_t arg_off = 0x200;   /* string scratch area in the obd page */
    int argc = 0;
    /* argv = cmdline tokens, then bootargs tokens (bootargs kept last). */
    for (int chan = 0; chan < 2 && argc < 64; chan++) {
        const char *src = (chan == 0) ? cmdline : bootargs;
        if (!src) {
            continue;
        }
        char *buf = g_strdup(src);
        char *save = NULL;
        for (char *tok = strtok_r(buf, " \t", &save);
             tok && argc < 64; tok = strtok_r(NULL, " \t", &save)) {
            size_t len = strlen(tok);
            if (arg_off + len + 1 > sizeof(obd)) {
                break;
            }
            memcpy(obd + arg_off, tok, len + 1);
            stl_be_p(obd + OBD_ARGV_OFF + 4u * argc,
                     (uint32_t)(desc_phys + arg_off));
            arg_off += len + 1;
            argc++;
        }
        g_free(buf);
    }

    stl_be_p(obd + OBD_ARGC_OFF, argc);
    info_report("Octeon: kernel cmdline (%d args=%s%s%s): %s", argc,
                cmdline, bootargs ? " bootargs=" : "", bootargs ? bootargs : "",
                cmdline);
    arbator_boot_write(desc_phys, obd, sizeof(obd));

    info_report("Octeon: boot descriptor chain at phys 0x%" PRIx64 ": "
                "bootmem@0x%" PRIx64 " bootinfo@0x%" PRIx64
                " desc@0x%" PRIx64 " (kseg0 0x%" PRIx64 ")",
                base, bootmem_phys, bootinfo_phys, desc_phys, desc_kseg0);
    return desc_kseg0;
}

/* Mask-BootROM stand-in: lay the chain stage-1.5 reads via the kseg2 c0 window --
 * bootmem head @0x0, cvmx_bootinfo @0x1000 (CRC region) and the loader descriptor
 * @0x012a3e68 (k0[0] sub-struct ptr, k0[4] flags|1, k0[56] dram, k0[76]). */
#define OCTEON_LOW_BOOTDESC_PHYS 0x012a3e68ULL
void arbator_octeon_lay_low_bootinfo(void)
{
    uint64_t ram_bytes = octeon_soc.ddr_size ?
                         octeon_soc.ddr_size : 256ULL * MiB;
    uint32_t dram_mb   = (uint32_t)(ram_bytes / MiB);

    /* 1. cvmx_bootmem_desc @0x0: head points at a block covering all of RAM. */
    {
        uint8_t bmd[0x1000] = { 0 };
        stq_be_p(bmd + BMD_HEAD_ADDR_OFF, 0x2000);   /* free-list head */
        stl_be_p(bmd + BMD_MAJOR_VERSION_OFF, 3);
        arbator_boot_write(0, bmd, sizeof(bmd));
        /* Free block covering [0x2000, ramsize) */
        uint8_t bh[16] = { 0 };
        stq_be_p(bh + BLK_NEXT_OFF, 0);              /* list tail */
        stq_be_p(bh + BLK_SIZE_OFF, 0x2000ULL + (ram_bytes - 0x2000ULL));
        arbator_boot_write(0x2000, bh, sizeof(bh));
    }

    /* 2. cvmx_bootinfo @0x1000: fills the CRC region [0x1000..0x2000). */
    {
        uint8_t bi[0x1000] = { 0 };
        stl_be_p(bi + CBI_MAJOR_VERSION_OFF, 1);
        stl_be_p(bi + CBI_MINOR_VERSION_OFF, 3);
        /* The loader reads [+0x38] as 64-bit dram and [+0x44] as eclock; [+0x38]
         * overlaps phy_mem_desc_addr (+0x3c), so write only the dram field. */
        stq_be_p(bi + CBI_DRAM_SIZE_OFF,  ram_bytes);            /* +0x38 (ld) */
        stl_be_p(bi + CBI_ECLOCK_HZ_OFF,  100000000);            /* +0x44 (lw): match CvmCount 100MHz */
        stl_be_p(bi + CBI_DCLOCK_HZ_OFF,  800000000);            /* +0x48 */
        stl_be_p(bi + CBI_BOARD_TYPE_OFF, 28);                   /* +0x50 */
        arbator_boot_write(0x1000, bi, sizeof(bi));
    }

    /* 3. loader bootstrap descriptor @0x012a3e68 (kseg2 0xffffffffc02a3e68):
     * k0[0] -> cvmx_bootinfo(0x1000), whose [+0x38]/[+0x44] are dram/eclock. */
    {
        uint8_t k0[0x100] = { 0 };
        stl_be_p(k0 + 0x00, 0x1000);           /* k0[0] sub-struct ptr -> cvmx_bootinfo */
        stl_be_p(k0 + 0x04, 0x1);              /* k0[4] flags (loader ORs in |1) */
        stq_be_p(k0 + 0x38, (uint64_t)dram_mb);   /* k0[56] dram_size (MB) */
        stl_be_p(k0 + 0x4c, 0xc0000000u);      /* k0[76] = 0xc0000000 */
        arbator_boot_write(OCTEON_LOW_BOOTDESC_PHYS, k0, sizeof(k0));
    }

    info_report("Octeon: G2 low-DDR boot chain laid: bootmem@0x0 bootinfo@0x1000"
                " desc@0x012a3e68 (kseg2 0xffffffffc02a3e68) dram=%u MB",
                dram_mb);
}

/* Strip the vendor kernel out of the `kernel` flash partition (bare LZMA stream,
 * header "H3C_+k+f", body at +0x100) and UHI-boot it, bypassing the bootloader.
 * Returns true iff a kernel was loaded. */
