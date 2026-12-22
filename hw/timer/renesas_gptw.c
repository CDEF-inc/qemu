/*
 * Renesas general PWM timer (GPTW), the 16 channels of the RX74M
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 24
 *
 * The sawtooth-wave PWM mode counting up: the counter, the compare matches
 * of GTCCRA and GTCCRB with the output functions of GTIOR (table 24.4), the
 * forced duty of GTUDDTYC, the single buffers of GTCCRA, GTCCRB and GTPR,
 * the start and stop (GTCR.CST, GTSTR, GTSTP) and the write protection
 * (GTWP). The outputs are gpio lines that change at the time of each cycle
 * end or compare match.
 *
 * Not modelled: the other modes and counting down, the interrupts and A/D
 * converter start requests, input capture, the double buffers, dead time,
 * the hardware start, stop and clear sources and the output negation. The
 * count clock is PCLKD whatever GTCLKCR.BPEN says.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/registerfields.h"
#include "hw/timer/renesas_gptw.h"
#include "migration/vmstate.h"

/* Common registers */
REG32(GTCLKCR, 0x10)
    FIELD(GTCLKCR, BPEN, 0, 1)

/* Channel registers */
REG32(GTWP, 0x00)
    FIELD(GTWP, WP, 0, 1)
    FIELD(GTWP, PRKEY, 8, 8)
REG32(GTSTR, 0x04)
REG32(GTSTP, 0x08)
REG32(GTCR, 0x2c)
    FIELD(GTCR, CST, 0, 1)
    FIELD(GTCR, MD, 16, 3)
    FIELD(GTCR, TPCS, 23, 4)
REG32(GTUDDTYC, 0x30)
    FIELD(GTUDDTYC, UD, 0, 1)
REG32(GTIOR, 0x34)
REG32(GTST, 0x3c)
REG32(GTBER, 0x40)
    FIELD(GTBER, CCRA, 16, 2)
    FIELD(GTBER, CCRB, 18, 2)
    FIELD(GTBER, PR, 20, 2)
REG32(GTCNT, 0x48)
REG32(GTCCRA, 0x4c)
REG32(GTCCRF, 0x60)
REG32(GTPR, 0x64)
REG32(GTPBR, 0x68)

/* GTIOR fields of output m (0: A, 1: B) */
#define GTIO(ior, m)    ((ior) >> (16 * (m)) & 0x1f)
#define OXDFLT(m)       (1u << (6 + 16 * (m)))
#define OXHLD(m)        (1u << (7 + 16 * (m)))
#define OXE(m)          (1u << (8 + 16 * (m)))
/* GTUDDTYC.OxDTY: 10b forces a duty of 0 %, 11b of 100 % */
#define OXDTY(v, m)     ((v) >> (16 + 8 * (m)) & 3)
#define FORCED          2

/*
 * gtccr[] is in address order: GTCCRA, B, C, E, D, F. The buffer of output
 * m's GTCCR is GTCCRC for A, GTCCRE for B.
 */
#define CCR_BUF(m)      (2 + (m))

static bool gptw_running(GPTWChannel *c)
{
    return (c->gtcr & R_GTCR_CST_MASK) && clock_get_hz(c->gpt->gtclk);
}

/* GTCLK counts per count: 2^TPCS (1 to 1024) */
static uint64_t gptw_div(GPTWChannel *c)
{
    return 1ull << MIN(FIELD_EX32(c->gtcr, GTCR, TPCS), 10);
}

/* The counts from base_ns to now */
static uint64_t gptw_ticks(GPTWChannel *c, int64_t now)
{
    if (now <= c->base_ns) {
        return 0;
    }
    return muldiv64(now - c->base_ns, clock_get_hz(c->gpt->gtclk),
                    NANOSECONDS_PER_SECOND) / gptw_div(c);
}

static void gptw_set_level(GPTWChannel *c, int m, bool level)
{
    c->level[m] = level;
    qemu_set_irq(c->gpt->out[2 * c->n + m], (c->gtior & OXE(m)) && level);
}

/* An output function of table 24.4: 00 keep, 01 low, 10 high, 11 toggle */
static void gptw_act(GPTWChannel *c, int m, unsigned fn)
{
    if (fn) {
        gptw_set_level(c, m, fn == 3 ? !c->level[m] : fn == 2);
    }
}

/* Takes on GTUDDTYC.OxDTY, as at a start or a cycle end. */
static void gptw_take_duty(GPTWChannel *c)
{
    for (int m = 0; m < 2; m++) {
        c->forced[m] = OXDTY(c->gtuddtyc, m);
        if (c->forced[m] & FORCED) {
            gptw_set_level(c, m, c->forced[m] & 1);
        }
    }
}

/*
 * The counter goes from GTPR to 0: buffer transfers, then the forced duty
 * or the output function of the cycle end, also at the end of a forced
 * duty (GTUDDTYC.OxDTYR = 0)
 */
static void gptw_cycle_end(GPTWChannel *c)
{
    if (FIELD_EX32(c->gtber, GTBER, PR) == 1) {
        c->gtpr = c->gtpbr;
    }
    gptw_take_duty(c);
    for (int m = 0; m < 2; m++) {
        unsigned buf = m ? FIELD_EX32(c->gtber, GTBER, CCRB) :
                           FIELD_EX32(c->gtber, GTBER, CCRA);

        if (buf == 1) {
            c->gtccr[m] = c->gtccr[CCR_BUF(m)];
        }
        if (!(c->forced[m] & FORCED)) {
            gptw_act(c, m, GTIO(c->gtior, m) >> 2 & 3);
        }
    }
}

static void gptw_compare(GPTWChannel *c, int m)
{
    if (!(c->forced[m] & FORCED)) {
        gptw_act(c, m, GTIO(c->gtior, m) & 3);
    }
}

/*
 * The counts from cnt to the next event: a compare match with GTCCRA or
 * GTCCRB (the counter reaches the value) or the cycle end (it goes from
 * GTPR to 0, or wraps if it is above GTPR).
 */
static uint64_t gptw_to_event(GPTWChannel *c)
{
    uint64_t next = c->cnt > c->gtpr ? (uint64_t)UINT32_MAX - c->cnt + 1 :
                                       (uint64_t)c->gtpr - c->cnt + 1;

    for (int m = 0; m < 2; m++) {
        uint32_t ccr = c->gtccr[m];

        if (ccr > c->cnt && ccr - c->cnt < next) {
            next = ccr - c->cnt;
        }
    }
    return next;
}

/* Counts on to `ticks`, with the events on the way. */
static void gptw_run_to(GPTWChannel *c, uint64_t ticks)
{
    while (c->ticks < ticks) {
        uint64_t step = gptw_to_event(c);

        if (c->ticks + step > ticks) {
            c->cnt += ticks - c->ticks;
            c->ticks = ticks;
            return;
        }
        c->ticks += step;
        /*
         * The cycle ends after GTPR, or at the overflow when the counter
         * is above GTPR; a compare match above GTPR is not the end.
         */
        if (c->cnt + step > (c->cnt > c->gtpr ? UINT32_MAX : c->gtpr)) {
            c->cnt = 0;
            gptw_cycle_end(c);
        } else {
            c->cnt += step;
        }
        for (int m = 0; m < 2; m++) {
            if (c->gtccr[m] == c->cnt) {
                gptw_compare(c, m);
            }
        }
    }
}

/* Handles the events up to now and schedules the next one. */
static void gptw_update(GPTWChannel *c, int64_t now)
{
    if (!gptw_running(c)) {
        timer_del(&c->timer);
        return;
    }
    gptw_run_to(c, gptw_ticks(c, now));
    timer_mod(&c->timer,
              c->base_ns +
              muldiv64_round_up((c->ticks + gptw_to_event(c)) * gptw_div(c),
                                NANOSECONDS_PER_SECOND,
                                clock_get_hz(c->gpt->gtclk)));
}

/* Before the count clock changes: count up to now, and from now on. */
static void gptw_rebase(GPTWChannel *c, int64_t now)
{
    if (gptw_running(c)) {
        gptw_run_to(c, gptw_ticks(c, now));
    }
    c->base_ns = now;
    c->ticks = 0;
}

static void gptw_timer(void *opaque)
{
    gptw_update(opaque, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void gptw_start_stop(GPTWChannel *c, bool start, int64_t now)
{
    if (start == !!(c->gtcr & R_GTCR_CST_MASK)) {
        return;
    }
    gptw_rebase(c, now);
    if (start) {
        c->gtcr |= R_GTCR_CST_MASK;
        if (FIELD_EX32(c->gtcr, GTCR, MD) != 0 ||
            !(c->gtuddtyc & R_GTUDDTYC_UD_MASK)) {
            qemu_log_mask(LOG_UNIMP, "renesas_gptw: GPTW%d: only the "
                          "sawtooth-wave PWM mode counting up\n", c->n);
        }
    } else {
        c->gtcr &= ~R_GTCR_CST_MASK;
    }
    /* The initial output, or the output while stopped (unless OxHLD) */
    for (int m = 0; m < 2; m++) {
        if (!(c->gtior & OXHLD(m))) {
            gptw_set_level(c, m, start ? GTIO(c->gtior, m) >> 4 :
                                         !!(c->gtior & OXDFLT(m)));
        }
    }
    if (start) {
        gptw_take_duty(c);
    }
    gptw_update(c, now);
}

static uint32_t gptw_cst_bits(RenesasGPTWState *s)
{
    uint32_t v = 0;

    for (int n = 0; n < GPTW_NR_CH; n++) {
        v |= (s->ch[n].gtcr & R_GTCR_CST_MASK) << n;
    }
    return v;
}

static uint64_t gptw_ch_read(GPTWChannel *c, hwaddr reg, int64_t now)
{
    gptw_update(c, now);
    switch (reg) {
    case A_GTWP:
        return c->gtwp;
    case A_GTSTR:
    case A_GTSTP:
        return gptw_cst_bits(c->gpt);
    case A_GTCR:
        return c->gtcr;
    case A_GTUDDTYC:
        return c->gtuddtyc;
    case A_GTIOR:
        return c->gtior;
    case A_GTST:
        return 0;
    case A_GTBER:
        return c->gtber;
    case A_GTCNT:
        return c->cnt;
    case A_GTCCRA ... A_GTCCRF:
        return c->gtccr[(reg - A_GTCCRA) / 4];
    case A_GTPR:
        return c->gtpr;
    case A_GTPBR:
        return c->gtpbr;
    }
    qemu_log_mask(LOG_UNIMP, "renesas_gptw: GPTW%d: read at 0x%" HWADDR_PRIX
                  " not implemented\n", c->n, reg);
    return 0;
}

static void gptw_ch_write(GPTWChannel *c, hwaddr reg, uint32_t val,
                          int64_t now)
{
    RenesasGPTWState *s = c->gpt;

    if (reg == A_GTWP) {
        if (FIELD_EX32(val, GTWP, PRKEY) == 0xa5) {
            c->gtwp = val & R_GTWP_WP_MASK;
        }
        return;
    }
    if (c->gtwp & R_GTWP_WP_MASK) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_gptw: GPTW%d: write at 0x%"
                      HWADDR_PRIX " while GTWP protects it\n", c->n, reg);
        return;
    }
    gptw_update(c, now);
    switch (reg) {
    case A_GTSTR:
    case A_GTSTP:
        for (int n = 0; n < GPTW_NR_CH; n++) {
            if (val & (1u << n)) {
                gptw_start_stop(&s->ch[n], reg == A_GTSTR, now);
            }
        }
        return;
    case A_GTCR:
        if ((val ^ c->gtcr) & R_GTCR_TPCS_MASK) {
            gptw_rebase(c, now);
        }
        c->gtcr = (c->gtcr & R_GTCR_CST_MASK) |
                  (val & 0xff878f30);
        /* Also reschedules with a new TPCS while CST stays 1 */
        gptw_start_stop(c, val & R_GTCR_CST_MASK, now);
        break;
    case A_GTUDDTYC:
        c->gtuddtyc = val & 0x1f0f0003;
        if (!(c->gtcr & R_GTCR_CST_MASK)) {
            gptw_take_duty(c);
        }
        break;
    case A_GTIOR:
        c->gtior = val & 0xefdfffff;
        for (int m = 0; m < 2; m++) {
            gptw_set_level(c, m, c->level[m]);
        }
        break;
    case A_GTST:
        break;
    case A_GTBER:
        c->gtber = val & 0xffff000f;
        if (FIELD_EX32(c->gtber, GTBER, CCRA) > 1 ||
            FIELD_EX32(c->gtber, GTBER, CCRB) > 1 ||
            FIELD_EX32(c->gtber, GTBER, PR) > 1) {
            qemu_log_mask(LOG_UNIMP,
                          "renesas_gptw: double buffers not implemented\n");
        }
        break;
    case A_GTCNT:
        c->cnt = val;
        break;
    case A_GTCCRA ... A_GTCCRF:
        c->gtccr[(reg - A_GTCCRA) / 4] = val;
        break;
    case A_GTPR:
        c->gtpr = val;
        break;
    case A_GTPBR:
        c->gtpbr = val;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "renesas_gptw: GPTW%d: write at 0x%"
                      HWADDR_PRIX " not implemented\n", c->n, reg);
        return;
    }
    gptw_update(c, now);
}

/* GTCLKCR works in module stop; the channels do not answer then. */
static bool gptw_stopped(RenesasGPTWState *s, hwaddr addr)
{
    if (addr < 0x100 || clock_get_hz(s->gtclk)) {
        return false;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_gptw: access at 0x%" HWADDR_PRIX
                  " while the module is stopped\n", addr);
    return true;
}

static uint64_t gptw_read(void *opaque, hwaddr addr, unsigned size)
{
    RenesasGPTWState *s = opaque;

    if (gptw_stopped(s, addr)) {
        return 0;
    }
    if (addr < 0x100) {
        return addr == A_GTCLKCR ? s->gtclkcr : 0;
    }
    return gptw_ch_read(&s->ch[addr / 0x100 - 1], addr & 0xff,
                        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static void gptw_write(void *opaque, hwaddr addr, uint64_t val,
                       unsigned size)
{
    RenesasGPTWState *s = opaque;

    if (gptw_stopped(s, addr)) {
        return;
    }
    if (addr < 0x100) {
        if (addr != A_GTCLKCR) {
            qemu_log_mask(LOG_UNIMP, "renesas_gptw: write at 0x%"
                          HWADDR_PRIX " not implemented\n", addr);
        } else if (clock_get_hz(s->gtclk)) {
            qemu_log_mask(LOG_GUEST_ERROR, "renesas_gptw: GTCLKCR written "
                          "after the module stop was released\n");
        } else {
            s->gtclkcr = val & R_GTCLKCR_BPEN_MASK;
        }
        return;
    }
    gptw_ch_write(&s->ch[addr / 0x100 - 1], addr & 0xff, val,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

static const MemoryRegionOps gptw_ops = {
    .read = gptw_read,
    .write = gptw_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void gptw_clock_update(void *opaque, ClockEvent event)
{
    RenesasGPTWState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int n = 0; n < GPTW_NR_CH; n++) {
        if (event == ClockPreUpdate) {
            gptw_rebase(&s->ch[n], now);
        } else {
            s->ch[n].base_ns = now;
            gptw_update(&s->ch[n], now);
        }
    }
}

static void gptw_reset_hold(Object *obj, ResetType type)
{
    RenesasGPTWState *s = RENESAS_GPTW(obj);

    s->gtclkcr = 0;
    for (int n = 0; n < GPTW_NR_CH; n++) {
        GPTWChannel *c = &s->ch[n];

        timer_del(&c->timer);
        c->gtwp = 0;
        c->gtcr = 0;
        c->gtuddtyc = R_GTUDDTYC_UD_MASK;
        c->gtior = 0;
        c->gtber = 0;
        for (int i = 0; i < ARRAY_SIZE(c->gtccr); i++) {
            c->gtccr[i] = UINT32_MAX;
        }
        c->gtpr = UINT32_MAX;
        c->gtpbr = UINT32_MAX;
        c->cnt = 0;
        c->base_ns = 0;
        c->ticks = 0;
        c->forced[0] = c->forced[1] = 0;
        gptw_set_level(c, 0, false);
        gptw_set_level(c, 1, false);
    }
}

static void gptw_init(Object *obj)
{
    RenesasGPTWState *s = RENESAS_GPTW(obj);

    memory_region_init_io(&s->iomem, obj, &gptw_ops, s, TYPE_RENESAS_GPTW,
                          GPTW_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out(DEVICE(obj), s->out, GPTW_NR_OUT);
    s->gtclk = qdev_init_clock_in(DEVICE(obj), "gtclk", gptw_clock_update, s,
                                  ClockPreUpdate | ClockUpdate);
    for (int n = 0; n < GPTW_NR_CH; n++) {
        s->ch[n].gpt = s;
        s->ch[n].n = n;
        timer_init_ns(&s->ch[n].timer, QEMU_CLOCK_VIRTUAL, gptw_timer,
                      &s->ch[n]);
    }
}

static const VMStateDescription vmstate_gptw_ch = {
    .name = "renesas-gptw-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, GPTWChannel),
        VMSTATE_UINT32(gtwp, GPTWChannel),
        VMSTATE_UINT32(gtcr, GPTWChannel),
        VMSTATE_UINT32(gtuddtyc, GPTWChannel),
        VMSTATE_UINT32(gtior, GPTWChannel),
        VMSTATE_UINT32(gtber, GPTWChannel),
        VMSTATE_UINT32_ARRAY(gtccr, GPTWChannel, 6),
        VMSTATE_UINT32(gtpr, GPTWChannel),
        VMSTATE_UINT32(gtpbr, GPTWChannel),
        VMSTATE_UINT32(cnt, GPTWChannel),
        VMSTATE_INT64(base_ns, GPTWChannel),
        VMSTATE_UINT64(ticks, GPTWChannel),
        VMSTATE_UINT8_ARRAY(forced, GPTWChannel, 2),
        VMSTATE_BOOL_ARRAY(level, GPTWChannel, 2),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_gptw = {
    .name = TYPE_RENESAS_GPTW,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(gtclk, RenesasGPTWState),
        VMSTATE_UINT32(gtclkcr, RenesasGPTWState),
        VMSTATE_STRUCT_ARRAY(ch, RenesasGPTWState, GPTW_NR_CH, 1,
                             vmstate_gptw_ch, GPTWChannel),
        VMSTATE_END_OF_LIST()
    }
};

static void gptw_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_gptw;
    dc->desc = "Renesas general PWM timer (GPTW)";
    rc->phases.hold = gptw_reset_hold;
}

static const TypeInfo gptw_types[] = {
    {
        .name = TYPE_RENESAS_GPTW,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasGPTWState),
        .instance_init = gptw_init,
        .class_init = gptw_class_init,
    }
};

DEFINE_TYPES(gptw_types)
