/*
 * Renesas 12-bit D/A converter (DAC12), two channels
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 63
 *
 * The registers of both channels and the output that goes to the internal
 * peripherals (DACR0.DAOUTDIS = 1), which the A/D converter reads. Not
 * modelled: the DAn pins, the output amplifier and its offset (DACR2), the
 * synchronisation with the A/D converter and the security attributes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/registerfields.h"
#include "hw/misc/renesas_dac12.h"
#include "migration/vmstate.h"

REG16(DADR, 0x00)
REG32(DACR0, 0x04)
    FIELD(DACR0, DACEN, 0, 1)
    FIELD(DACR0, DAE, 15, 1)
    FIELD(DACR0, DAOE, 28, 1)
    FIELD(DACR0, DAOUTEN, 30, 1)
    FIELD(DACR0, DAOUTDIS, 31, 1)
REG32(DACR1, 0x08)
    FIELD(DACR1, DPSEL, 16, 1)
REG32(DACR2, 0x0c)

/* Whether channel n converts: its DACEN, or DAE of channel 0 */
static bool dac12_enabled(RenesasDAC12State *s, int n)
{
    return (s->dacr0[n] & R_DACR0_DACEN_MASK) ||
           (s->dacr0[0] & R_DACR0_DAE_MASK);
}

uint32_t renesas_dac12_internal_uv(RenesasDAC12State *s, int n,
                                   uint32_t vref_uv)
{
    uint32_t data;

    if (!clock_get_hz(s->pclk) || !dac12_enabled(s, n) ||
        !(s->dacr0[n] & R_DACR0_DAOUTDIS_MASK)) {
        return 0;
    }
    data = s->dacr1[n] & R_DACR1_DPSEL_MASK ? s->dadr[n] >> 4 :
                                              s->dadr[n] & 0xfff;
    return (uint64_t)data * vref_uv / 4096;
}

static bool dac12_stopped(RenesasDAC12State *s, hwaddr addr)
{
    if (clock_get_hz(s->pclk)) {
        return false;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_dac12: access at 0x%" HWADDR_PRIX
                  " while the module is stopped\n", addr);
    return true;
}

static uint64_t dac12_read(void *opaque, hwaddr addr, unsigned size)
{
    RenesasDAC12State *s = opaque;
    int n = addr / 0x100;

    if (dac12_stopped(s, addr)) {
        return 0;
    }
    switch (addr & 0xff) {
    case A_DADR:
        return s->dadr[n];
    case A_DACR0:
        return s->dacr0[n];
    case A_DACR1:
        return s->dacr1[n];
    case A_DACR2:
        return s->dacr2[n];
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_dac12: read at 0x%" HWADDR_PRIX
                  "\n", addr);
    return 0;
}

static void dac12_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    RenesasDAC12State *s = opaque;
    int n = addr / 0x100;
    uint32_t mask;

    if (dac12_stopped(s, addr)) {
        return;
    }
    switch (addr & 0xff) {
    case A_DADR:
        s->dadr[n] = val & (s->dacr1[n] & R_DACR1_DPSEL_MASK ? 0xfff0 :
                                                              0x0fff);
        return;
    case A_DACR0:
        mask = R_DACR0_DACEN_MASK | R_DACR0_DAOE_MASK;
        if (n == 0) {
            mask |= R_DACR0_DAE_MASK;
        }
        /* DAOUTEN and DAOUTDIS change only while the channel is off. */
        if (!dac12_enabled(s, n)) {
            mask |= R_DACR0_DAOUTEN_MASK | R_DACR0_DAOUTDIS_MASK;
        }
        s->dacr0[n] = (s->dacr0[n] & ~mask) | (val & mask);
        return;
    case A_DACR1:
        s->dacr1[n] = val & R_DACR1_DPSEL_MASK;
        return;
    case A_DACR2:
        s->dacr2[n] = val;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_dac12: write at 0x%" HWADDR_PRIX
                  "\n", addr);
}

static const MemoryRegionOps dac12_ops = {
    .read = dac12_read,
    .write = dac12_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 2,
    .valid.max_access_size = 4,
};

static void dac12_reset_hold(Object *obj, ResetType type)
{
    RenesasDAC12State *s = RENESAS_DAC12(obj);

    memset(s->dadr, 0, sizeof(s->dadr));
    memset(s->dacr0, 0, sizeof(s->dacr0));
    memset(s->dacr1, 0, sizeof(s->dacr1));
    memset(s->dacr2, 0, sizeof(s->dacr2));
}

static void dac12_init(Object *obj)
{
    RenesasDAC12State *s = RENESAS_DAC12(obj);

    memory_region_init_io(&s->iomem, obj, &dac12_ops, s, TYPE_RENESAS_DAC12,
                          DAC12_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", NULL, NULL, 0);
}

static const VMStateDescription vmstate_dac12 = {
    .name = TYPE_RENESAS_DAC12,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(pclk, RenesasDAC12State),
        VMSTATE_UINT16_ARRAY(dadr, RenesasDAC12State, DAC12_NR_CH),
        VMSTATE_UINT32_ARRAY(dacr0, RenesasDAC12State, DAC12_NR_CH),
        VMSTATE_UINT32_ARRAY(dacr1, RenesasDAC12State, DAC12_NR_CH),
        VMSTATE_UINT32_ARRAY(dacr2, RenesasDAC12State, DAC12_NR_CH),
        VMSTATE_END_OF_LIST()
    }
};

static void dac12_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_dac12;
    dc->desc = "Renesas 12-bit D/A converter";
    rc->phases.hold = dac12_reset_hold;
}

static const TypeInfo dac12_types[] = {
    {
        .name = TYPE_RENESAS_DAC12,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasDAC12State),
        .instance_init = dac12_init,
        .class_init = dac12_class_init,
    }
};

DEFINE_TYPES(dac12_types)
