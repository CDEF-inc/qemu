/*
 * Renesas clock frequency accuracy measurement circuit (CAC), one unit
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 10
 *
 * Counts a clock during a number of cycles of a reference clock. The main
 * clock, the MOCO, PLL output P / 16 and PCLKB can be either of them. Unit 1
 * measures PLL1's output P and unit 2 PLL2's; a unit has the PLL clock only
 * if the board connects "pll". The CACREF pin, the other clocks and the
 * interrupts (which go through an interrupt group) are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/registerfields.h"
#include "hw/misc/renesas_cac.h"
#include "migration/vmstate.h"

REG8(CACR0, 0x0)
    FIELD(CACR0, CFME, 0, 1)
REG8(CACR1, 0x1)
    FIELD(CACR1, CACREFE, 0, 1)
    FIELD(CACR1, FMCS, 1, 3)
    FIELD(CACR1, TCSS, 4, 2)
    FIELD(CACR1, EDGES, 6, 2)
REG8(CACR2, 0x2)
    FIELD(CACR2, RPS, 0, 1)
    FIELD(CACR2, RSCS, 1, 3)
    FIELD(CACR2, RCDS, 4, 2)
REG8(CAICR, 0x3)
REG8(CASTR, 0x4)
    FIELD(CASTR, FERRF, 0, 1)
    FIELD(CASTR, MENDF, 1, 1)
    FIELD(CASTR, OVFF, 2, 1)
REG16(CAULVR, 0x6)
REG16(CALLVR, 0x8)
REG16(CACNTBR, 0xa)

static uint32_t cac_clock_hz(RenesasCACState *s, unsigned sel)
{
    switch (sel) {
    case 0:
        return clock_get_hz(s->mosc);
    case 1:
        if (clock_has_source(s->pll)) {
            return clock_get_hz(s->pll) / 16;
        }
        break;
    case 3:
        return clock_get_hz(s->moco);
    case 5:
        return clock_get_hz(s->pck);
    }
    qemu_log_mask(LOG_UNIMP, "renesas_cac: clock %u not implemented\n", sel);
    return 0;
}

/*
 * The frequency of the valid edges of the reference, before its divider
 * (both edges count twice); 0 if there are none
 */
static uint64_t cac_edge_hz(RenesasCACState *s)
{
    uint64_t hz;

    if (!(s->cacr2 & R_CACR2_RPS_MASK)) {
        qemu_log_mask(LOG_UNIMP, "renesas_cac: CACREF not implemented\n");
        return 0;
    }
    hz = cac_clock_hz(s, FIELD_EX32(s->cacr2, CACR2, RSCS));
    if (FIELD_EX32(s->cacr1, CACR1, EDGES) == 2) {
        hz *= 2;
    }
    return hz;
}

static uint32_t cac_ref_div(RenesasCACState *s)
{
    static const uint16_t div[4] = { 32, 128, 1024, 8192 };

    return div[FIELD_EX32(s->cacr2, CACR2, RCDS)];
}

/* The time between two valid edges of the reference, 0 if there are none */
static uint64_t cac_period_ns(RenesasCACState *s)
{
    uint64_t hz = cac_edge_hz(s);

    return hz ? muldiv64(cac_ref_div(s), NANOSECONDS_PER_SECOND, hz) : 0;
}

static void cac_schedule(RenesasCACState *s)
{
    uint64_t period = 0;

    if ((s->cacr0 & R_CACR0_CFME_MASK) && clock_is_enabled(s->pck)) {
        period = cac_period_ns(s);
    }
    if (period) {
        timer_mod(&s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + period);
    } else {
        timer_del(&s->timer);
    }
}

/* A valid edge of the reference: the first one starts the counter. */
static void cac_edge(void *opaque)
{
    static const uint8_t tcss[4] = { 1, 4, 8, 32 };
    RenesasCACState *s = opaque;
    uint64_t n;

    if (s->started) {
        /* From the ratio of the clocks: the period in ns is rounded. */
        n = muldiv64(cac_ref_div(s),
                     cac_clock_hz(s, FIELD_EX32(s->cacr1, CACR1, FMCS)),
                     cac_edge_hz(s)) /
            tcss[FIELD_EX32(s->cacr1, CACR1, TCSS)];
        if (n > UINT16_MAX) {
            s->castr |= R_CASTR_OVFF_MASK;
        }
        s->cacntbr = n;
        if (n > s->caulvr || n < s->callvr) {
            s->castr |= R_CASTR_FERRF_MASK;
        }
        s->castr |= R_CASTR_MENDF_MASK;
    }
    s->started = true;
    cac_schedule(s);
}

static uint64_t cac_read(void *opaque, hwaddr offset, unsigned size)
{
    RenesasCACState *s = opaque;

    if (!clock_is_enabled(s->pck)) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_cac: read at 0x%" HWADDR_PRIX
                                       " while the module is stopped\n",
                      offset);
        return 0;
    }
    switch (offset) {
    case A_CACR0:
        return s->cacr0;
    case A_CACR1:
        return s->cacr1;
    case A_CACR2:
        return s->cacr2;
    case A_CAICR:
        return s->caicr;
    case A_CASTR:
        return s->castr;
    case A_CAULVR:
        return s->caulvr;
    case A_CALLVR:
        return s->callvr;
    case A_CACNTBR:
        return s->cacntbr;
    }
    return 0;
}

static void cac_write(void *opaque, hwaddr offset, uint64_t val,
                      unsigned size)
{
    RenesasCACState *s = opaque;

    if (!clock_is_enabled(s->pck)) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_cac: write at 0x%" HWADDR_PRIX
                                       " while the module is stopped\n",
                      offset);
        return;
    }
    switch (offset) {
    case A_CACR0:
        val &= R_CACR0_CFME_MASK;
        if (val != s->cacr0) {
            s->cacr0 = val;
            s->started = false;
            cac_schedule(s);
        }
        break;
    case A_CACR1:
    case A_CACR2:
        if (s->cacr0 & R_CACR0_CFME_MASK) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "renesas_cac: CACR%u written while measuring\n",
                          (unsigned)offset);
            break;
        }
        if (offset == A_CACR1) {
            s->cacr1 = val;
        } else {
            s->cacr2 = val;
        }
        break;
    case A_CAICR:
        s->caicr = val & 0x07;
        /* FERRFCL, MENDFCL and OVFFCL clear the flags at the same place. */
        s->castr &= ~(val >> 4 & 0x07);
        break;
    case A_CAULVR:
        s->caulvr = val;
        break;
    case A_CALLVR:
        s->callvr = val;
        break;
    }
}

static bool cac_accepts(void *opaque, hwaddr offset, unsigned size,
                        bool is_write, MemTxAttrs attrs)
{
    return size == (offset < A_CAULVR ? 1 : 2);
}

static const MemoryRegionOps cac_ops = {
    .read = cac_read,
    .write = cac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 2,
    .valid.accepts = cac_accepts,
    .impl.min_access_size = 1,
    .impl.max_access_size = 2,
};

/* A change of PCLKB or of a clock to measure starts the measurement again. */
static void cac_clock_update(void *opaque, ClockEvent event)
{
    RenesasCACState *s = opaque;

    s->started = false;
    cac_schedule(s);
}

static void cac_reset_hold(Object *obj, ResetType type)
{
    RenesasCACState *s = RENESAS_CAC(obj);

    timer_del(&s->timer);
    s->cacr0 = 0;
    s->cacr1 = 0;
    s->cacr2 = 0;
    s->caicr = 0;
    s->castr = 0;
    s->caulvr = 0;
    s->callvr = 0;
    s->cacntbr = 0;
    s->started = false;
}

static void cac_init(Object *obj)
{
    RenesasCACState *s = RENESAS_CAC(obj);
    DeviceState *dev = DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &cac_ops, s, TYPE_RENESAS_CAC, 0xc);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->pck = qdev_init_clock_in(dev, "pck", cac_clock_update, s, ClockUpdate);
    s->mosc = qdev_init_clock_in(dev, "mosc", cac_clock_update, s,
                                 ClockUpdate);
    s->moco = qdev_init_clock_in(dev, "moco", cac_clock_update, s,
                                 ClockUpdate);
    s->pll = qdev_init_clock_in(dev, "pll", cac_clock_update, s, ClockUpdate);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, cac_edge, s);
}

static const VMStateDescription vmstate_cac = {
    .name = TYPE_RENESAS_CAC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(pck, RenesasCACState),
        VMSTATE_CLOCK(mosc, RenesasCACState),
        VMSTATE_CLOCK(moco, RenesasCACState),
        VMSTATE_CLOCK(pll, RenesasCACState),
        VMSTATE_TIMER(timer, RenesasCACState),
        VMSTATE_UINT8(cacr0, RenesasCACState),
        VMSTATE_UINT8(cacr1, RenesasCACState),
        VMSTATE_UINT8(cacr2, RenesasCACState),
        VMSTATE_UINT8(caicr, RenesasCACState),
        VMSTATE_UINT8(castr, RenesasCACState),
        VMSTATE_UINT16(caulvr, RenesasCACState),
        VMSTATE_UINT16(callvr, RenesasCACState),
        VMSTATE_UINT16(cacntbr, RenesasCACState),
        VMSTATE_BOOL(started, RenesasCACState),
        VMSTATE_END_OF_LIST()
    }
};

static void cac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_cac;
    rc->phases.hold = cac_reset_hold;
}

static const TypeInfo cac_types[] = {
    {
        .name = TYPE_RENESAS_CAC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasCACState),
        .instance_init = cac_init,
        .class_init = cac_class_init,
    }
};

DEFINE_TYPES(cac_types)
