/*
 * Realtek RTL9607C switch core: chip ID, MIIM (external PHY MDIO), hardware
 * I2C for the pt7c4337 RTC and per-port status at phys 0x1b000000.  Packet
 * forwarding is delegated to the shared SwitchCore data plane.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/net/rtl9607c_switch.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "qemu/module.h"

/* ===================================================================
 * Switch window, phys 0x1b000000 (SDK ioal base 0xbb000000).
 *   chip info @0x10000: family 0x9607, rev 3, bit4, version 0 -> 0x96071810
 *     (checked by _mac_probe_tool_chipInfo_get)
 *   LX divisor @0x1f054: LX = 1000/((reg&0xf)+5) MHz
 * Everything else is plain RAM so SDK register pokes do not fault.
 * =================================================================== */
#define RTL_SW_SIZE   0x2000000      /* 0x1b000000..0x1d000000, 32MB
                                        (ioal_init.h SWCORE_MEM_SIZE) */
#define RTL_SW_CHIP   0x10000        /* chip info register      */
/* Per-port status (SDK reg 234) at 0x200 + 4*port. */
#define RTL_SW_PORT_STATUS  0x200
/* The low 0x20000 bytes hold the clock/divisor and GPIO registers; U-Boot
 * programs and reads them back to report CPU/LX/SCLK, so a 0 printed 0MHz. */
#define RTL_SW_RAM_SIZE 0x20000

/* MIIM indirect access (dal_rtl9607c_mdio_*): 0x23038 phy address,
 * 0x230b8 command/status (bit0 trigger, bit1 busy, bit11 RWOP, [10:6] MII
 * register), 0x230c4 read data, 0x230c0 write data.  An attached Motorcomm
 * YT8521SC is faked so the external PHY is recognised.
 */
#define RTL_SMI_PHY_ADDR   0x23038
#define RTL_SMI_CMD        0x230b8
#define RTL_SMI_WR_DATA    0x230c0
#define RTL_SMI_RD_DATA    0x230c4
/* Backing store covering the SMI block plus slack for neighbouring registers. */
#define RTL_SMI_RAM_SIZE   0x24000

/* Hardware I2C controller for the pt7c4337 RTC (rtk_i2c_seq_* ->
 * dal_rtl9607c_i2c_*): 0x23014 IO_MODE_EN (bit13 = I2C_EN), 0x000b4 IND_WD,
 * 0x000bc IND_ADR, 0x000c4 IND_CMD (bit3 BUSY, bit2 RWOP, bit1 ACK, bit0
 * START), 0x000cc IND_RD. */
#define RTL_I2C_MODE_EN  0x23014
#define RTL_I2C_IND_WD   0x000b4
#define RTL_I2C_IND_ADR  0x000bc
#define RTL_I2C_IND_CMD  0x000c4
#define RTL_I2C_IND_RD   0x000cc

static void rtl_sw_i2c_trigger(RTL9607CSwitchState *s);

/* YT8521SC register image for MII reg @reg; 0xffff means "no device", as
 * absent ports read all-ones on real hardware. */
static uint16_t rtl_smi_phy_reg_read(RTL9607CSwitchState *s, uint32_t reg)
{
    /* Only phy 0 and 4 carry the external PHY on the AC100v6. */
    if (s->smi_phy != 0 && s->smi_phy != 4) {
        return 0xffff;
    }
    switch (reg) {
    case 0x00:  return 0x1140;   /* BMCR  auto-neg, 1G capable        */
    case 0x01:  return 0x796d;   /* BMSR  link up (bit2), auto-neg
                                   * complete (bit5), 10/100/1G modes   */
    case 0x02:  return 0x0374;   /* PHYID1 YT8521SC upper             */
    case 0x03:  return 0x0c00;   /* PHYID2 YT8521SC lower             */
    case 0x04:  return 0x01e1;   /* ANAR                                 */
    case 0x05:  return 0x01e1;   /* ANLPAR                                */
    case 0x06:  return 0x0006;   /* ANER                                  */
    case 0x11:  return 0x8c01;   /* Motorcomm status: bit11=link up,
                                   * bits[15:14]=2 -> 1000Mbps,
                                   * bit10=1 -> status byte != 0 (gates
                                   * yt8521sc_phy_link_mode_get and
                                   * yt8521sc_duplex_set), low byte = 0x01
                                   * (speed/duplex getter needs low byte
                                   * == 1 so -(low^1) == 0)              */
    case 0x13:  return 0x0100;   /* Motorcomm XS/speed status          */
    default:    return 0xffff;
    }
}

static uint64_t rtl_sw_read(void *opaque, hwaddr addr, unsigned size)
{
    RTL9607CSwitchState *s = opaque;
    uint64_t val = 0;

    if (addr == RTL_SW_CHIP) {
        val = 0x96071810;           /* RTL9607C family/revision/version */
    } else if (addr == RTL_SMI_RD_DATA) {
        /* Same value in both 16-bit halves so any mask extraction sees it. */
        val = s->smi_data;
        if (s->smi_busy) {
            s->smi_busy = 0;
        }
    } else if (addr == RTL_SMI_CMD) {
        /* Status reads 0 so the busy/start poll terminates. */
        val = 0;
    } else if (addr == RTL_I2C_IND_CMD) {
        /* Status: [31:4] echo the command, bit3 BUSY=0 (transfer completes
         * immediately), bit2 RWOP echoed, bit1 ACK=1, bit0 START echoed.  The
         * driver polls bit3. */
        val = s->i2c_ind_cmd;
    } else if (addr == RTL_I2C_IND_RD) {
        val = s->i2c_ind_rd;
    } else if (addr == RTL_I2C_IND_ADR) {
        val = s->i2c_ind_adr;
    } else if (addr == RTL_I2C_IND_WD) {
        val = s->i2c_ind_wd;
    } else if (addr >= RTL_SW_PORT_STATUS &&
               addr < RTL_SW_PORT_STATUS + 8 * 4) {
        /* Per-port status: every port linked up @1G full duplex.  bit4 = link
         * (field799, swconfig), bit2 = duplex, [1:0] = flowctrl (2 = 1000M);
         * the speed itself comes from the external PHY via SMI, not here. */
        val = 0x00000016;
    } else if (addr + size <= RTL_SW_RAM_SIZE) {
        memcpy(&val, s->ram + addr, size);
    } else if (addr < RTL_SMI_RAM_SIZE) {
        /* ram_hi backs [RTL_SW_RAM_SIZE, RTL_SMI_RAM_SIZE). */
        memcpy(&val, s->ram_hi + (addr - RTL_SW_RAM_SIZE), size);
    }
    return val;
}

static void rtl_sw_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    RTL9607CSwitchState *s = opaque;

    /* Backing store so the SDK's read-modify-write cycles observe their own
     * writes (host-native; QEMU swaps for DEVICE_NATIVE_ENDIAN). */
    if (addr + size <= RTL_SW_RAM_SIZE) {
        memcpy(s->ram + addr, &val, size);
    } else if (addr < RTL_SMI_RAM_SIZE) {
        memcpy(s->ram_hi + (addr - RTL_SW_RAM_SIZE), &val,
               MIN(size, sizeof(uint32_t)));
    }

    if (addr == RTL_SMI_PHY_ADDR && size == 4) {
        s->smi_phy = val & 0x1f;   /* PHY address being scanned */
    } else if (addr == RTL_SMI_WR_DATA && size == 4) {
        s->smi_wdata = val;
    } else if (addr == RTL_SMI_CMD && size == 4) {
        s->smi_cmd = val;
        if (val & 1) {             /* CMD trigger (fid249 = bit0 START) */
            uint32_t reg  = (val >> 6) & 0x1f;  /* fid244 = bits[10:6] */
            /* RWOP is bit4 (fid246): a read command is (reg<<6)|0xfff801 and a
             * write (reg<<6)|0xfff811.  bit10 belongs to the reg field, so it
             * must not select the direction. */
            uint32_t rwop = (val >> 4) & 1;
            uint32_t data;
            if (rwop) {            /* write: absorb, report done */
                data = s->smi_wdata;
            } else {               /* read */
                data = rtl_smi_phy_reg_read(s, reg);
            }
            /* replicate across both halves (see read above) */
            s->smi_data = (data << 16) | data;
            s->smi_busy = 1;
        }
    } else if (addr == RTL_I2C_IND_WD && size == 4) {
        s->i2c_ind_wd = val;
    } else if (addr == RTL_I2C_IND_ADR && size == 4) {
        s->i2c_ind_adr = val;
    } else if (addr == RTL_I2C_IND_CMD && size == 4) {
        s->i2c_ind_cmd = val;
        if (val & 1) {             /* START: trigger one transfer */
            rtl_sw_i2c_trigger(s);
        }
    } else if (addr == RTL_I2C_IND_RD && size == 4) {
        s->i2c_ind_rd = val;
    }
}

/* One indirect I2C transfer: IND_ADR selects the RTC register, IND_CMD bit2
 * (RWOP) the direction.  The transfer completes immediately: BUSY is cleared
 * and ACK set on the status word. */
static void rtl_sw_i2c_trigger(RTL9607CSwitchState *s)
{
    const uint8_t slave = 0x68;
    const uint8_t reg  = s->i2c_ind_adr & 0xff;
    const bool   write = (s->i2c_ind_cmd >> 2) & 1;
    uint32_t mode_en = 0;

    /* Only drive the bus when I2C_EN (IO_MODE_EN 0x23014 bit13) is set. */
    if (RTL_I2C_MODE_EN >= RTL_SW_RAM_SIZE) {
        memcpy(&mode_en,
               s->ram_hi + (RTL_I2C_MODE_EN - RTL_SW_RAM_SIZE),
               MIN(sizeof(mode_en),
                   RTL_SMI_RAM_SIZE - RTL_I2C_MODE_EN));
    }
    if (!(mode_en & (1u << 13))) {
        s->i2c_ind_cmd = (s->i2c_ind_cmd & ~0x0au) | 0x02u;  /* busy=0 ack=1 */
        return;
    }

    if (write) {
        i2c_start_transfer(s->i2c_bus, slave, true);
        i2c_send(s->i2c_bus, reg);
        i2c_send(s->i2c_bus, s->i2c_ind_wd & 0xff);
        i2c_end_transfer(s->i2c_bus);
    } else {
        i2c_start_transfer(s->i2c_bus, slave, true);
        i2c_send(s->i2c_bus, reg);
        i2c_end_transfer(s->i2c_bus);
        i2c_start_transfer(s->i2c_bus, slave, false);
        s->i2c_ind_rd = i2c_recv(s->i2c_bus);
        i2c_nack(s->i2c_bus);
        i2c_end_transfer(s->i2c_bus);
    }
    s->i2c_ind_cmd = (s->i2c_ind_cmd & ~0x0au) | 0x02u;  /* busy=0 ack=1 */
}

static const MemoryRegionOps rtl_sw_ops = {
    .read  = rtl_sw_read,
    .write = rtl_sw_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rtl9607c_switch_realize(DeviceState *dev, Error **errp)
{
    RTL9607CSwitchState *s = RTL9607C_SWITCH(dev);

    s->ram = g_malloc0(RTL_SW_RAM_SIZE);
    s->ram_hi = g_malloc0(RTL_SMI_RAM_SIZE - RTL_SW_RAM_SIZE);

    /* pt7c4337 RTC (0x68) on an emulated bus; START on IND_CMD triggers. */
    s->i2c_bus = i2c_init_bus(dev, "rtl-sw-i2c");
    i2c_slave_create_simple(s->i2c_bus, "pt7c4337", 0x68);

    memory_region_init_io(&s->mmio, OBJECT(dev), &rtl_sw_ops, s,
                          "rtl.switch", RTL_SW_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);

    /* vlan_tag_in_vtu=true because the Realtek SDK configures VLAN
     * membership per-(port,VLAN) through /proc/net/muti_vlan. */
    switch_core_init(&s->core, s->num_ports, s->cpu_port_id, true);
}

static const Property rtl9607c_switch_properties[] = {
    DEFINE_PROP_UINT8("num-ports", RTL9607CSwitchState, num_ports, 10),
    DEFINE_PROP_UINT8("cpu-port-id", RTL9607CSwitchState, cpu_port_id, 5),
};

static void rtl9607c_switch_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rtl9607c_switch_realize;
    dc->user_creatable = false;
    device_class_set_props(dc, rtl9607c_switch_properties);
}

static const TypeInfo rtl9607c_switch_info = {
    .name          = TYPE_RTL9607C_SWITCH,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RTL9607CSwitchState),
    .class_init    = rtl9607c_switch_class_init,
};

static void rtl9607c_switch_register_types(void)
{
    type_register_static(&rtl9607c_switch_info);
}

type_init(rtl9607c_switch_register_types);
