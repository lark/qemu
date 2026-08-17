/*
 * Realtek RTL8198D interrupt controller (GIMR/GISR) and TC0 timer.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/intc/rtl8198d_ictl.h"
#include "hw/core/qdev.h"
#include "hw/core/irq.h"
#include "qemu/module.h"

/* ===================================================================
 * ICTL (GIMR/GISR) + TC0, phys 0x18003000 (kseg1 0xB8003000).  The kernel is
 * built with CONFIG_MIPS_EXTERNAL_TIMER and uses TC0 as clock event source:
 * CDBR = divisor, TC0DATA = reload count, TCCNR = enable/mode, TCIR = IE.
 * Each underflow sets TC0IP and GISR bit8; the cascade output is wired to
 * CPU hardware line IP2, which bsp_irq_dispatch() checks first.
 * =================================================================== */
#define RTL_ICTL_SIZE   0x200          /* covers ICTL (0x00..) + TC (0x100..) */
#define RTL_GIMR        0x00           /* ICTL interrupt mask            */
#define RTL_GISR        0x04           /* ICTL interrupt status (W1C)    */
#define RTL_TC_OFF      0x100
#define RTL_TC0DATA     0x00           /* reload count (count<<8)        */
#define RTL_TC0CNT      0x08           /* current counter                */
#define RTL_TCCNR       0x10           /* timer control                  */
#define RTL_TCIR        0x14           /* interrupt ctrl: IE/ IP         */
#define RTL_CDBR        0x18           /* clock divider                  */
#define RTL_TC0EN       (1u << 31)
#define RTL_TC0IE       (1u << 31)
#define RTL_TC0IP       (1u << 29)
#define RTL_DIVF_OFFSET 16
#define RTL_TCD_OFFSET  8
/* TC0's GIMR/GISR bit: the kernel's gisr_translate_d2c maps bit8 -> IRQ 15
 * and bit12 to -1 (unused), matching BSP_TC0_IE/IP = (1 << 8). */
#define RTL_TC0_GISR_BIT (1u << 8)
#define RTL_SYS_CLK_HZ  200000000ULL

static void rtl_intc_update_irq(RTL8198DICTLState *s)
{
    /* Assert only for an enabled pending source.  Asserting on GISR alone
     * would ignore GIMR and storm, because the kernel never W1C-clears a bit
     * it does not consider enabled. */
    bool pend = (s->gimr & s->gisr) != 0;
    qemu_set_irq(s->out, pend);
}

static void rtl_tc_rearm(RTL8198DICTLState *s)
{
    if (!(s->tccnr & RTL_TC0EN)) {
        timer_del(s->timer);
        return;
    }
    uint32_t divisor = (s->cdb >> RTL_DIVF_OFFSET) & 0xFFFF;
    uint32_t count   = s->tc0data >> RTL_TCD_OFFSET;
    if (divisor == 0) divisor = 1;
    if (count == 0)   count = 1;
    /* period = count / (SYS_CLK / divisor) = count * divisor / SYS_CLK */
    s->period_ns = (uint64_t)count * divisor * 1000000000ULL / RTL_SYS_CLK_HZ;
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->period_ns);
}

static void rtl_tc_tick(void *opaque)
{
    RTL8198DICTLState *s = opaque;

    s->tc0_count += (s->tc0data >> RTL_TCD_OFFSET);
    s->tcir |= RTL_TC0IP;
    s->gisr |= RTL_TC0_GISR_BIT;
    rtl_intc_update_irq(s);
    if (s->tccnr & RTL_TC0EN) {
        timer_mod(s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->period_ns);
    }
}

static uint64_t rtl_intc_read(void *opaque, hwaddr off, unsigned size)
{
    RTL8198DICTLState *s = opaque;

    switch (off) {
    case RTL_GIMR: return s->gimr;
    case RTL_GISR: return s->gisr;
    default:
        if (off >= RTL_TC_OFF) {
            switch (off - RTL_TC_OFF) {
            case RTL_TC0DATA: return s->tc0data;
            case RTL_TC0CNT:  return s->tc0_count;
            case RTL_TCCNR:   return s->tccnr;
            case RTL_TCIR:    return s->tcir;
            case RTL_CDBR:    return s->cdb;
            default:          return 0;
            }
        }
        return 0;
    }
}

static void rtl_intc_write(void *opaque, hwaddr off, uint64_t val,
                           unsigned size)
{
    RTL8198DICTLState *s = opaque;

    switch (off) {
    case RTL_GIMR:
        s->gimr = val;
        rtl_intc_update_irq(s);
        break;
    case RTL_GISR:
        /* W1C: the kernel writes back the pending bits; an overwrite would
         * leave the bit set and re-assert IP2 on every dispatch. */
        s->gisr &= ~(uint32_t)val;
        rtl_intc_update_irq(s);
        break;
    default:
        if (off >= RTL_TC_OFF) {
            switch (off - RTL_TC_OFF) {
            case RTL_TC0DATA: s->tc0data = val; break;
            case RTL_TC0CNT:  s->tc0_count = val; break;
            case RTL_TCCNR:
                s->tccnr = val;
                rtl_tc_rearm(s);
                break;
            case RTL_TCIR:
                if (val & RTL_TC0IE) s->tcir |= RTL_TC0IE;
                else                 s->tcir &= ~RTL_TC0IE;
                if (val & RTL_TC0IP) {      /* acknowledge underflow */
                    s->tcir &= ~RTL_TC0IP;
                    s->gisr &= ~RTL_TC0_GISR_BIT;
                }
                rtl_intc_update_irq(s);
                break;
            case RTL_CDBR: s->cdb = val; break;
            }
        }
        break;
    }
}

static const MemoryRegionOps rtl_intc_ops = {
    .read  = rtl_intc_read,
    .write = rtl_intc_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void rtl8198d_ictl_realize(DeviceState *dev, Error **errp)
{
    RTL8198DICTLState *s = RTL8198D_ICTL(dev);

    memory_region_init_io(&s->mmio, OBJECT(dev), &rtl_intc_ops, s,
                          "rtl.ictl-tc", RTL_ICTL_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->out);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtl_tc_tick, s);
    rtl_tc_rearm(s);   /* tccnr==0 -> timer stays disarmed */
}

static void rtl8198d_ictl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rtl8198d_ictl_realize;
    dc->user_creatable = false;
}

static const TypeInfo rtl8198d_ictl_info = {
    .name          = TYPE_RTL8198D_ICTL,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RTL8198DICTLState),
    .class_init    = rtl8198d_ictl_class_init,
};

static void rtl8198d_ictl_register_types(void)
{
    type_register_static(&rtl8198d_ictl_info);
}

type_init(rtl8198d_ictl_register_types);
