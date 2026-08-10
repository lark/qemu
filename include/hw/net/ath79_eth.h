/*
 * Atheros AR7xxx/AR9xxx/QCA956x integrated Ethernet switch (AR8216, AR8229,
 * S17, AR8327, AR8337, S17Q).  Frame forwarding lives in the shared
 * SwitchCore data plane.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ATH79_ETH_H
#define ATH79_ETH_H

#include "qom/object.h"
#include "hw/core/sysbus.h"
#include "net/net.h"
#include "hw/net/switch_core.h"

#define TYPE_ATH79_ETH "ath79-eth"
OBJECT_DECLARE_SIMPLE_TYPE(ATH79EthState, ATH79_ETH)

/* Port array is sized in instance_init so the machine can attach -netdev
 * backends to external ports before realize. */
#define ATH79_MAX_SWITCH_PORTS  8

/* Driven over the MDIO bus of a GMAC; back-pointer for the CPU-port path. */
struct ATH79GMACState;

typedef enum {
    ATH79_ETH_AR8216 = 0,
    ATH79_ETH_AR8229,
    ATH79_ETH_S17,
    ATH79_ETH_AR8327,
    ATH79_ETH_AR8337,
    ATH79_ETH_S17Q,
    ATH79_ETH_MAX
} ATH79EthFamily;

/* ===================================================================
 * Port speed
 * =================================================================== */
typedef enum {
    ATH79_PORT_SPEED_10   = 0,
    ATH79_PORT_SPEED_100  = 1,
    ATH79_PORT_SPEED_1000 = 2,
} ATH79PortSpeed;

typedef enum {
    ATH79_PORT_TYPE_COPPER = 0,
    ATH79_PORT_TYPE_SGMII  = 1,
    ATH79_PORT_TYPE_RGMII  = 2,
} ATH79PortType;

typedef struct ATH79EthFamilyInfo {
    const char *name;
    uint8_t     max_ports;
    uint32_t    max_vlans;
    uint32_t    max_mac_entries;
    bool        support_1g;
    bool        support_mirror;
    bool        support_trunk;
    bool        support_eee;
    /* QCA8K-style (AR8327/AR8337/S17Q): the VTU entry carries a per-port
     * egress mode, so one port can be tagged in one VLAN and untagged in
     * another.  False for AR934x-style parts, where PORT_CTRL holds a
     * single tag mode per port and hybrid mode is impossible. */
    bool        vlan_tag_in_vtu;
    uint8_t     num_queues_per_port;
    uint32_t    port_ctrl_offset;
    uint32_t    reg_map_size;
} ATH79EthFamilyInfo;

typedef struct ATH79MacEntry {
    MACAddr   mac;
    uint16_t  fid;
    uint8_t   port;
    bool      is_static;
    uint32_t  age_timer;
    QTAILQ_ENTRY(ATH79MacEntry) node;
} ATH79MacEntry;

struct ATH79EthState {
    SysBusDevice  parent_obj;

    uint8_t                   family;
    const ATH79EthFamilyInfo *info;

    MemoryRegion              mmio;

    uint8_t                  *regs;
    uint32_t                  reg_size;

    /* Owns the port array, VLAN tables and external-port NICs. */
    SwitchCore                core;

    QTAILQ_HEAD(, ATH79MacEntry) mac_table;
    uint32_t                  mac_table_count;
    QemuMutex                 mac_lock;

    bool      learning;
    uint32_t  aging_time_ms;

    qemu_irq  irq;

    QEMUTimer *aging_timer;
    QEMUTimer *phy_timer;

    /* QCA8K/TP9343 "page + split address" MDIO protocol. */
    uint32_t  mdio_page;   /* latched by a write to PHY 0x18, reg 0 */

    /* GMAC driving this switch's MDIO bus; NULL for GMAC1-only boards. */
    struct ATH79GMACState *cpu_gmac;
};

/* MDIO access: route a Clause-22 register access to the switch register file.
 * Returns 0 on success, -1 for addresses that do not belong to the switch. */
int ath79_eth_mdio_read(ATH79EthState *s, uint32_t phy, uint32_t reg,
                        uint16_t *val);
void ath79_eth_mdio_write(ATH79EthState *s, uint32_t phy, uint32_t reg,
                          uint16_t val);

#endif /* ATH79_ETH_H */
