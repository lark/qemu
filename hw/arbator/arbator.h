/*
 * Arbator Platform Framework
 *
 * Architecture-agnostic data model and registry describing embedded
 * network SoC platforms.  The framework only deals with static
 * descriptors (SoC type, flash partitions, network interfaces, GPIO
 * entries, base addresses) and a runtime registry keyed by model name.
 *
 * CPU creation, boot protocol and arch-specific peripheral wiring are
 * NOT part of this framework; each target arch provides its own thin
 * machine glue under hw/<arch>/ that consumes these descriptors and
 * registers its boards via arbator_platform_register().
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ARBATOR_H
#define ARBATOR_H

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/sysbus.h"
#include "hw/net/switch_core.h"
#include "system/block-backend.h"

/* ===================================================================
 * SoC type enumeration
 *
 * A 32-bit value treated as unsigned.  The high 16 bits form a vendor
 * ID space; the low 16 bits are the vendor's own SoC-type space.  SoCs
 * from different vendors (Atheros/QCA, Realtek, and future ARM/RISC-V
 * vendors) are therefore distinguishable by the framework without
 * knowing their architecture.
 *
 * These are opaque identifiers only; the mapping from an ArbatorSoCType
 * to a concrete CPU model / peripheral layout is the responsibility of
 * the per-arch machine glue, which sets ArbatorPlatformDesc::cpu_model.
 * =================================================================== */
typedef enum ArbatorSoCType {
    /* Vendor ID space — high 16 bits. */
    SOC_VENDOR_ATHEROS = 0x0001U << 16,
    SOC_VENDOR_REALTEK = 0x0002U << 16,
    SOC_VENDOR_OCTEON = 0x0003U << 16,
    SOC_VENDOR_ECONET = 0x0004U << 16,

    /* Atheros / Qualcomm Atheros (low 16 bits = vendor SoC type) */
    SOC_AR9331 = SOC_VENDOR_ATHEROS | 30,
    SOC_AR9344 = SOC_VENDOR_ATHEROS | 44,

    SOC_QCA9531 = SOC_VENDOR_ATHEROS | 50,
    SOC_QCA9533 = SOC_VENDOR_ATHEROS | 53,

    SOC_QCA9561 = SOC_VENDOR_ATHEROS | 70,
    SOC_QCA9563 = SOC_VENDOR_ATHEROS | 71,

    /* Realtek */
    SOC_RTL8198D = SOC_VENDOR_REALTEK | 0,

    /* Cavium OCTEON (MIPS64 embedded network SoC) */
    SOC_OCTEON_CN30XX = SOC_VENDOR_OCTEON | 0,

    /* EcoNet (ARM) */
    SOC_EN7523 = SOC_VENDOR_ECONET | 7523,
} ArbatorSoCType;

/* ===================================================================
 * Flash partition descriptor
 * =================================================================== */
typedef struct ArbatorFlashPartition {
    const char *name;
    uint32_t    offset;
    uint32_t    size;
    bool        read_only;
} ArbatorFlashPartition;

/* ===================================================================
 * Host network backend binding
 *
 * Panel port numbers follow the hardware numbering on the chassis: the
 * WAN port comes first, then the LAN ports, and fixed WLAN/management
 * ports that are wired straight to the CPU continue the sequence.  The
 * numbering is continuous; whether a panel port reaches the CPU through
 * a switch or through a dedicated MAC is a property of the board and is
 * described by that board's endpoint array, not by the port number.
 *
 * The machine exposes one string property per panel port ("port1" ..
 * "port32").  A value names the host backend:
 *
 *   tap0            create a tap device with ifname tap0
 *   tap:tap0        same, explicit form
 *   user            SLIRP user-mode networking with default settings
 *   id:<netdev>     attach the existing -netdev with that id
 *
 * A port left unset stays unconnected.  There is no positional
 * command-line fallback: the backend of every port is explicit.
 * =================================================================== */
#define ARBATOR_NET_MAX_PORTS 32

typedef struct ArbatorNetPorts {
    char *spec[ARBATOR_NET_MAX_PORTS];
} ArbatorNetPorts;

typedef enum ArbatorNetEndpointKind {
    ARBATOR_NET_ENDPOINT_SWITCH,
    ARBATOR_NET_ENDPOINT_DIRECT,
} ArbatorNetEndpointKind;

typedef struct ArbatorNetEndpoint {
    ArbatorNetEndpointKind  kind;

    /* ARBATOR_NET_ENDPOINT_SWITCH: external switch port to attach to. */
    SwitchCore             *core;
    unsigned                port;

    /* ARBATOR_NET_ENDPOINT_DIRECT: board hook for a CPU-attached MAC. */
    bool                  (*attach)(void *opaque, NetClientState *nc,
                                    Error **errp);
    void                   *opaque;
} ArbatorNetEndpoint;

/* Register the "port1".."port32" machine properties.  ports_offset is
 * offsetof(<machine state>, net_ports). */
void arbator_net_add_port_properties(ObjectClass *oc, ptrdiff_t ports_offset);

/* Resolve the port specs against the board endpoints and attach the
 * backends.  Must be called after the switch cores are initialized and
 * before they are realized. */
bool arbator_net_bind(const ArbatorNetPorts *ports,
                      const ArbatorNetEndpoint *endpoints,
                      unsigned n_endpoints, Error **errp);

/* ===================================================================
 * Platform descriptor (compile-time constant)
 * =================================================================== */
typedef struct ArbatorPlatformDesc {
    const char *name;
    const char *board_name;     /* kernel board=<name> parameter (NULL -> use .name) */
    const char *compatible;
    const char *vendor;
    const char *model;

    ArbatorSoCType soc_type;
    const char *cpu_model;
    uint64_t    cpu_freq_hz;

    uint64_t    ram_size_mb;

    uint32_t    flash_size_mb;
    const ArbatorFlashPartition *partitions;
    uint8_t     num_partitions;

    hwaddr          kernel_load_addr; /* physical addr for raw kernel load */

    const char      *default_cmdline; /* used when no -append is given */
    const char      *cmdline_extra; /* appended to kernel command line */
    const char      *bootargs_extra; /* appended after kernel cmdline args */
} ArbatorPlatformDesc;

/* ===================================================================
 * Registry API
 * =================================================================== */
void arbator_platform_register(const ArbatorPlatformDesc *desc);
const ArbatorPlatformDesc *arbator_platform_lookup(const char *name);
void arbator_platform_list(void);

/* Resolve the machine's "model" property, handling "list" and exiting with
 * a diagnostic when no model is set or the name is unknown. */
const ArbatorPlatformDesc *arbator_platform_require(const char *model);

/* Add a string machine property backed by a char * field at @offset. */
void arbator_platform_add_str_property(ObjectClass *oc, const char *name,
                                       ptrdiff_t offset,
                                       const char *description);

/* ===================================================================
 * Flash image helpers
 *
 * Every arbator machine takes the same "-M ...,flash=<path>" property: a
 * writable raw image of the board's whole flash chip.
 * =================================================================== */

/*
 * Open a flash image as a raw block backend.  The explicit format avoids
 * probing, which would otherwise make the block layer reject writes to the
 * first 512 bytes (the flash bootloader area).
 *
 * arbator_flash_attach() opens the image, attaches it to @dev's drive
 * property and returns the backend now owned by the device.  The temporary
 * backend created while opening is released, so no extra backend leaks.
 */
BlockBackend *arbator_flash_attach(DeviceState *dev, const char *prop,
                                   const char *path, Error **errp);

/* ===================================================================
 * LZMA / kernel-buffer load helpers
 *
 * Boards that boot a vendor kernel stored LZMA-compressed inside a flash
 * partition (e.g. the Cavium OCTEON "kernel" partition) can reuse these
 * framework helpers instead of binding liblzma themselves.
 * =================================================================== */

/*
 * Locate a raw LZMA-alone stream inside a flash partition by scanning for
 * the LZMA-alone props magic (0x5d 0x00 0x00 ...).  This lets boards whose
 * header length differs from 0x100 stay robust.  Returns a pointer to the
 * stream and stores the remaining bytes in *stream_len; NULL if none found.
 */
const uint8_t *arbator_lzma_stream(const uint8_t *part, size_t part_size,
                                   size_t *stream_len);

#if defined(CONFIG_LZMA)
/*
 * Decompress a raw LZMA-alone stream (found with arbator_lzma_stream())
 * into a freshly g_malloc'd buffer.  Returns NULL on decode failure; on
 * success stores the decompressed length in *out_len.  Only available
 * when liblzma was found (CONFIG_LZMA).
 */
uint8_t *arbator_decompress_lzma(const uint8_t *lz, size_t in_size,
                                 size_t *out_len);
#endif

/*
 * Load a raw kernel/ELF image held in a memory buffer through load_elf().
 * translate_fn is the architecture's vaddr->phys mapping hook (NULL for
 * identity); elf_machine/elf_data select the expected ELF ABI.  On success
 * returns the loaded byte count (>0) and fills entry/low/high.
 */
ssize_t arbator_load_kernel_buffer(const void *buf, size_t len,
                                   uint64_t (*translate_fn)(void *, uint64_t),
                                   void *translate_opaque,
                                   uint16_t elf_machine, int elf_data,
                                   uint64_t *entry, uint64_t *low,
                                   uint64_t *high);

#endif /* ARBATOR_H */