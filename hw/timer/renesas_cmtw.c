/*
 * Renesas 32-bit compare match timer W (CMTW), one unit
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 29
 *
 * The counter with the compare match with CMWCOR and its interrupt CMWI.
 * The input captures, the output compares and the pins are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/registerfields.h"
#include "hw/timer/renesas_cmtw.h"
#include "migration/vmstate.h"

REG16(CMWSTR, 0x00)
    FIELD(CMWSTR, STR, 0, 1)
REG16(CMWCR, 0x04)
    FIELD(CMWCR, CKS, 0, 2)
    FIELD(CMWCR, CMWIE, 3, 1)
    FIELD(CMWCR, OCICIE, 4, 4)
    FIELD(CMWCR, CMS, 9, 1)
    FIELD(CMWCR, CCLR, 13, 3)
REG16(CMWIOR, 0x08)
    FIELD(CMWIOR, OCICE, 0, 14)
    FIELD(CMWIOR, CMWE, 15, 1)
REG32(CMWCNT, 0x10)
REG32(CMWCOR, 0x14)

/* PCLK cycles per count: CKS 0..3 -> 8, 32, 128, 512 */
static uint32_t cmtw_div(RenesasCMTWState *s)
{
    return 8 << (2 * FIELD_EX32(s->cmwcr, CMWCR, CKS));
}

static uint32_t cmtw_max(RenesasCMTWState *s)
{
    return s->cmwcr & R_CMWCR_CMS_MASK ? UINT16_MAX : UINT32_MAX;
}

static bool cmtw_compares(RenesasCMTWState *s)
{
    return s->cmwior & R_CMWIOR_CMWE_MASK;
}

/* Whether the compare match with CMWCOR clears the counter */
static bool cmtw_clears(RenesasCMTWState *s)
{
    return cmtw_compares(s) && FIELD_EX32(s->cmwcr, CMWCR, CCLR) == 0;
}

/* Counts since tick */
static uint64_t cmtw_counts(RenesasCMTWState *s, int64_t now)
{
    if (!s->running || now <= s->tick) {
        return 0;
    }
    return muldiv64(now - s->tick, clock_get_hz(s->pck),
                    NANOSECONDS_PER_SECOND) / cmtw_div(s);
}

/*
 * Counts from cnt to the first compare match, which comes on the count
 * after CMWCNT reaches CMWCOR, with the clearing (as the CMT's).
 */
static uint64_t cmtw_first(RenesasCMTWState *s)
{
    return (uint64_t)((s->cmwcor - s->cnt) & cmtw_max(s)) + 1;
}

/* Counts from a compare match to the next one */
static uint64_t cmtw_period(RenesasCMTWState *s)
{
    return (uint64_t)(cmtw_clears(s) ? s->cmwcor & cmtw_max(s) :
                      cmtw_max(s)) + 1;
}

static uint32_t cmtw_count(RenesasCMTWState *s, int64_t now)
{
    uint64_t counts = cmtw_counts(s, now);

    if (cmtw_clears(s) && counts >= cmtw_first(s)) {
        return (counts - cmtw_first(s)) % cmtw_period(s);
    }
    return (s->cnt + counts) & cmtw_max(s);
}

/*
 * Handle the compare matches up to now and schedule the next one. Every
 * access comes through here first, so that a guest that reads the counter
 * after a compare match also finds the interrupt requested.
 */
static void cmtw_update(RenesasCMTWState *s, int64_t now)
{
    uint64_t counts, first, period, matches;

    if (!s->running || !cmtw_compares(s) || !clock_is_enabled(s->pck)) {
        timer_del(&s->timer);
        return;
    }
    counts = cmtw_counts(s, now);
    first = cmtw_first(s);
    period = cmtw_period(s);
    matches = counts < first ? 0 : (counts - first) / period + 1;
    if (matches > s->matches) {
        s->matches = matches;
        if (s->cmwcr & R_CMWCR_CMWIE_MASK) {
            qemu_irq_pulse(s->cmwi);
        }
    }
    timer_mod(&s->timer,
              s->tick + muldiv64_round_up((first + s->matches * period) *
                                          cmtw_div(s), NANOSECONDS_PER_SECOND,
                                          clock_get_hz(s->pck)));
}

/* Count from the present value, before a setting changes. */
static void cmtw_sync(RenesasCMTWState *s, int64_t now)
{
    s->cnt = cmtw_count(s, now);
    s->tick = now;
    s->matches = 0;
}

static void cmtw_timer(void *opaque)
{
    cmtw_update(opaque, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static uint64_t cmtw_read(void *opaque, hwaddr offset, unsigned size)
{
    RenesasCMTWState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!clock_is_enabled(s->pck)) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_cmtw: read at 0x%" HWADDR_PRIX
                                       " while the module is stopped\n",
                      offset);
        return 0;
    }
    cmtw_update(s, now);
    switch (offset) {
    case A_CMWSTR:
        return s->running;
    case A_CMWCR:
        return s->cmwcr;
    case A_CMWIOR:
        return s->cmwior;
    case A_CMWCNT:
        return cmtw_count(s, now);
    case A_CMWCOR:
        return s->cmwcor;
    default:
        qemu_log_mask(LOG_UNIMP, "renesas_cmtw: read at 0x%" HWADDR_PRIX
                                 " not implemented\n", offset);
        return 0;
    }
}

static void cmtw_write(void *opaque, hwaddr offset, uint64_t val,
                       unsigned size)
{
    RenesasCMTWState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!clock_is_enabled(s->pck)) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_cmtw: write at 0x%"
                                       HWADDR_PRIX " while the module is "
                                       "stopped\n", offset);
        return;
    }
    cmtw_update(s, now);
    cmtw_sync(s, now);
    switch (offset) {
    case A_CMWSTR:
        s->running = val & R_CMWSTR_STR_MASK;
        break;
    case A_CMWCR:
        s->cmwcr = val & 0xe2fb;
        if (s->cmwcr & R_CMWCR_OCICIE_MASK ||
            FIELD_EX32(s->cmwcr, CMWCR, CCLR) >= 4) {
            qemu_log_mask(LOG_UNIMP, "renesas_cmtw: input capture and output "
                                     "compare not implemented\n");
        }
        break;
    case A_CMWIOR:
        s->cmwior = val & 0xbf3f;
        if (FIELD_EX32(s->cmwior, CMWIOR, OCICE)) {
            qemu_log_mask(LOG_UNIMP, "renesas_cmtw: input capture and output "
                                     "compare not implemented\n");
        }
        break;
    case A_CMWCNT:
        s->cnt = val;
        break;
    case A_CMWCOR:
        s->cmwcor = val;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "renesas_cmtw: write at 0x%" HWADDR_PRIX
                                 " not implemented\n", offset);
        break;
    }
    cmtw_update(s, now);
}

static bool cmtw_accepts(void *opaque, hwaddr offset, unsigned size,
                         bool is_write, MemTxAttrs attrs)
{
    return size == (offset < A_CMWCNT ? 2 : 4);
}

static const MemoryRegionOps cmtw_ops = {
    .read = cmtw_read,
    .write = cmtw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 2,
    .valid.max_access_size = 4,
    .valid.accepts = cmtw_accepts,
    .impl.min_access_size = 2,
    .impl.max_access_size = 4,
};

static void cmtw_pck_update(void *opaque, ClockEvent event)
{
    RenesasCMTWState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (event == ClockPreUpdate) {
        cmtw_update(s, now);
        cmtw_sync(s, now);
    } else {
        s->tick = now;
        cmtw_update(s, now);
    }
}

static void cmtw_reset_hold(Object *obj, ResetType type)
{
    RenesasCMTWState *s = RENESAS_CMTW(obj);

    timer_del(&s->timer);
    s->running = false;
    s->cmwcr = 0;
    s->cmwior = 0;
    s->cnt = 0;
    s->tick = 0;
    s->matches = 0;
    s->cmwcor = UINT32_MAX;
}

static void cmtw_init(Object *obj)
{
    RenesasCMTWState *s = RENESAS_CMTW(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &cmtw_ops, s,
                          TYPE_RENESAS_CMTW, 0x28);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->cmwi);
    s->pck = qdev_init_clock_in(DEVICE(obj), "pck", cmtw_pck_update, s,
                                ClockPreUpdate | ClockUpdate);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, cmtw_timer, s);
}

static const VMStateDescription vmstate_cmtw = {
    .name = TYPE_RENESAS_CMTW,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(pck, RenesasCMTWState),
        VMSTATE_TIMER(timer, RenesasCMTWState),
        VMSTATE_BOOL(running, RenesasCMTWState),
        VMSTATE_UINT16(cmwcr, RenesasCMTWState),
        VMSTATE_UINT16(cmwior, RenesasCMTWState),
        VMSTATE_UINT32(cnt, RenesasCMTWState),
        VMSTATE_INT64(tick, RenesasCMTWState),
        VMSTATE_UINT64(matches, RenesasCMTWState),
        VMSTATE_UINT32(cmwcor, RenesasCMTWState),
        VMSTATE_END_OF_LIST()
    }
};

static void cmtw_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_cmtw;
    rc->phases.hold = cmtw_reset_hold;
}

static const TypeInfo cmtw_types[] = {
    {
        .name = TYPE_RENESAS_CMTW,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasCMTWState),
        .instance_init = cmtw_init,
        .class_init = cmtw_class_init,
    }
};

DEFINE_TYPES(cmtw_types)
