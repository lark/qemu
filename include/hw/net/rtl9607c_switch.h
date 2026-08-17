/*
 * Realtek RTL9607C switch core at phys 0x1b000000: chip identification, MIIM
 * indirect registers, the I2C controller driving the pt7c4337 RTC and port
 * status.  Frame forwarding is delegated to the shared SwitchCore.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_NET_RTL9607C_SWITCH_H
#define HW_NET_RTL9607C_SWITCH_H

#include "hw/core/sysbus.h"
#include "hw/i2c/i2c.h"
#include "hw/net/switch_core.h"
#include "qemu/mem-reentrancy.h"
#include "qom/object.h"

#define TYPE_RTL9607C_SWITCH "rtl9607c-switch"
OBJECT_DECLARE_SIMPLE_TYPE(RTL9607CSwitchState, RTL9607C_SWITCH)

struct RTL9607CSwitchState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint8_t *ram;     /* backing store for the low register window */
    /* Backing store for the 0x230xx SMI block: guest writes there have no
     * modelled side effect but must survive SDK read-modify-write cycles. */
    uint8_t *ram_hi;

    uint32_t smi_phy;     /* PHY address from SMI_PHY_ADDR        */
    uint32_t smi_cmd;     /* last command written to SMI_CMD      */
    uint32_t smi_data;    /* data to return from SMI_RD_DATA      */
    uint32_t smi_wdata;   /* data written to SMI_WR_DATA          */
    uint32_t smi_busy;    /* nonzero while a transfer is in flight */

    I2CBus *i2c_bus;      /* pt7c4337 RTC at slave 0x68 */
    uint32_t i2c_ind_wd;  /* 0x000b4  indirect write data        */
    uint32_t i2c_ind_adr; /* 0x000bc  indirect address (RTC reg) */
    uint32_t i2c_ind_cmd; /* 0x000c4  command/status             */
    uint32_t i2c_ind_rd;  /* 0x000cc  indirect read data         */

    SwitchCore core;

    MemReentrancyGuard guard;   /* must be non-NULL or net.c crashes */

    uint8_t num_ports;
    uint8_t cpu_port_id;
};

#endif /* HW_NET_RTL9607C_SWITCH_H */
