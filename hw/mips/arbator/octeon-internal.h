/*
 * Arbator MIPS machine: Octeon SoC internal state shared by the octeon
 * machine files.  The model is a non-migratable singleton; this is not a
 * stable API.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MIPS_ARBATOR_OCTEON_INTERNAL_H
#define HW_MIPS_ARBATOR_OCTEON_INTERNAL_H

#include "qemu/osdep.h"
#include "chardev/char.h"
#include "hw/core/boards.h"
#include "hw/core/sysbus.h"
#include "hw/net/octeon_eth.h"
#include "hw/net/rtl8370m.h"
#include "system/memory.h"
#include "target/mips/cpu.h"
#include "arbator.h"

#define OCTEON_MAX_CORES 2

/* Cavium OCTEON MIO/CSR window; DMA-style offsets reach 4GB into it. */
#define OCTEON_MIO_BASE   0x0001180000000000ULL
#define MIO_WINDOW_SIZE   0x100000000ULL

/* IPD/FPA free-running I/O clock counters (delay calibration). */
#define OCTEON_IPD_BASE       0x14f0000000000ULL
#define OCTEON_IPD_SIZE       0x1000
#define OCTEON_DFM_CLK_BASE   0xfff26b00ULL
#define OCTEON_IO_HZ          800000000ULL

/* CIU block and the lines this board routes. */
#define OCTEON_CIU_BASE    0x0001070000000000ULL
#define OCTEON_CIU_SIZE    0x7000
#define CIU_UART0_LINE     34
#define CIU_MBOX_BASE_LINE 32

/* H3C SMP boot descriptor and secondary-release trap. */
#define OCT_H3C_BOOTDESC_PHYS 0x0000000000000700ULL
#define OCT_H3C_BOOTDESC_SIZE 0x40
#define OCT_H3C_MAGIC         0xaabbcc01ULL
/* Vendor kernel entry points and globals used by the H3C M60 image. */
#define OCT_H3C_PTR           0xffffffff80588cfcULL   /* octeon_hotplug_entry */
#define OCT_HAND_GP_PHYS      0x0000000000801008ULL   /* gp stashed by main */
#define OCT_HAND_SP_PHYS      0x0000000000801010ULL   /* sp stashed by main */
#define OCT_SMP_BOOTSTRAP_VA  0xffffffff8058b79cULL   /* smp_bootstrap */
#define OCT_BOOT_GLOBAL_PHYS  0x00000000007c9a50ULL
#define OCT_BOOT_GLOBAL_SIZE  0x8

/* MDIO controllers inside the MIO window. */
#define OCT_MIO_MDIO0_OFF 0x1800ULL
#define OCT_MIO_MDIO1_OFF 0x1900ULL
#define OCT_MIO_MDIO_SIZE 0x20ULL

/* Boot clock multiplier, per-core scratch and L2-as-RAM windows. */
#define OCT_BOOT_FREQ_BASE 0x11f0000000000ULL
#define OCT_SCRATCH_BASE   0x1fff8000ULL
#define OCT_IOBDMA_IO_ADDR 0x1fffa200ULL
#define OCTEON_L2CCAR_BASE 0x01000000ULL
#define OCTEON_L2CCAR_SIZE 0x100000u
#define OCT_L2C_CTL_DISIDXALIAS (1ULL << 0)

/* FDT/bootinfo locations shared by the bootinfo and flashboot paths. */
#define OCTEON_VALID_FDT_PHYS 0x8383e0ULL
#define CBI_FDT_ADDR_OFF      0x98

typedef struct OcteonUartHtx {
    Chardev *chr;
} OcteonUartHtx;

/* ------------------------------------------------------------------
 * Cross-file entry points
 * ------------------------------------------------------------------ */
void oct_ciu_update(int core);
void oct_ciu_set_uart0_line(void *opaque, int irq, int level);
void oct_ciu_set_pow_line(void *opaque, int irq, int level);
void oct_ddr_gate_open_fn(void);
void octeon_install_exception_stub(void);
void arbator_octeon_lay_low_bootinfo(void);
int arbator_octeon_build_fdt(hwaddr src_phys, hwaddr dst_phys);
uint64_t arbator_octeon_populate_bootinfo(uint64_t kernel_high_phys,
                                          uint64_t ram_size,
                                          const char *kernel_cmdline,
                                          const ArbatorPlatformDesc *desc,
                                          uint64_t *fdt_phys_out);
bool arbator_octeon_boot_kernel_from_flash(ArbatorMachineState *ams,
                                           MachineState *machine,
                                           const ArbatorPlatformDesc *desc);

extern const MemoryRegionOps oct_ciu_ops;
extern const MemoryRegionOps oct_mio_ops;
extern const MemoryRegionOps oct_mdio_ops;
extern const MemoryRegionOps oct_h3c_bootdesc_ops;
extern const MemoryRegionOps oct_boot_global_ops;
extern const MemoryRegionOps oct_boot_freq_ops;
extern const MemoryRegionOps oct_cvmseg_ops;
extern const MemoryRegionOps oct_iobdma_ops;
extern const MemoryRegionOps octeon_ipd_ops;
extern const MemoryRegionOps oct_dfm_ops;
extern const MemoryRegionOps octeon_uart_htx_ops;
extern const MemoryRegionOps oct_catchall_ops;

/* Per-core CVMSEG: 3 blocks x 128B (block 1 holds the TLS pointer). */
#define OCT_CVMSEG_SIZE 0x180

/* Per-core CIU interrupt state. */
typedef struct OcteonCiuState {
    uint64_t pending0[OCTEON_MAX_CORES]; /* per-core raw pending (SUM0)  */
    uint64_t en0[OCTEON_MAX_CORES];      /* per-core CIU_EN0 enable mask */
    uint64_t mbox[OCTEON_MAX_CORES];     /* per-core mailbox/IPI bits    */
    uint64_t gpio[OCTEON_MAX_CORES];     /* per-core GPIO output latch   */
    qemu_irq cpu_ip2[OCTEON_MAX_CORES];  /* per-core MIPS IP2 output     */
} OcteonCiuState;

/* MDIO controller state; the RTL8370M switch answers at phy address 0. */
typedef struct {
    uint64_t mode;    /* last written MODE */
    uint64_t dat;     /* last written DAT */
    uint64_t status;  /* bit17=busy, bit16=valid, [15:0]=data */
    RTL8370MState rtl;
} OcteonMdio;

/* Subregion priorities on the system memory bus. */
typedef enum ArbatorRegionPrio {
    ARBATOR_PRIO_CATCHALL = -1,
    ARBATOR_PRIO_MIO      =  0,
    ARBATOR_PRIO_DEVICE   =  1,
    ARBATOR_PRIO_BOOT     =  2,
    ARBATOR_PRIO_SCRATCH  =  3,
} ArbatorRegionPrio;

typedef struct OcteonSoCState {
    MIPSCPU *cpu;
    /* NIC data plane (FPA/POW/PKO/RX + GMX/AGL); pow-irq -> CIU line 15. */
    OcteonEthState *eth;
    OcteonCiuState ciu;
    OcteonMdio mdio[2];

    MemoryRegion *ddr_ram;
    uint64_t ddr_size;
    /* Boot Bus LOCAL window (phys [0x10000000,0x20000000)); both visible
     * windows alias this buffer, relocated by MIO_BOOT_LOC_CFG. */
    MemoryRegion *bootloc_ram;
    MemoryRegion *l2c_car;
    MemoryRegion m60_sfp_table;

    bool ddr_gate_open;
    uint64_t boot_global;   /* shadow of octeon_processor_boot, stored BE */

    struct {
        bool cpu1_launched;
        MIPSCPU *cpu1;
    } smp;

    struct {
        uint64_t lmc_reset_ctl;
        uint64_t lmc_seq_ctl;
        uint64_t lmc_phy_ctl;
        uint64_t l2c_cfg;
        volatile uint64_t l2c_ctl;
        uint64_t l2c_wpar_iobx;
        uint64_t lmc0_int;
        uint64_t l2c_tadx_int;
        uint64_t l2c_big_ctl;
        uint64_t chip_id;
        uint64_t lmc_wlevel[4];
        uint64_t lmc_rlevel[4];
        uint64_t boot_loc_cfg[2];
        uint64_t boot_loc_adr;
    } csr;

    uint8_t cvmseg[OCTEON_MAX_CORES][OCT_CVMSEG_SIZE];
    uint64_t cvmseg_tls[OCTEON_MAX_CORES];
} OcteonSoCState;

extern OcteonSoCState octeon_soc;

#endif /* HW_MIPS_ARBATOR_OCTEON_INTERNAL_H */
