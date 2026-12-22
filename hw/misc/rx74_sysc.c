/*
 * RX74M / RX74N system controller: clocks, module stop, write protection
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * sections 9 (clock generation circuit), 11 (low power consumption), 13
 * (register write protection), 66.2 (SRAM) and 67.5 (MRAM)
 *
 * The registers of the clock generation circuit and of the voltage scaling
 * with their write protection (PRCR_S), and the module stop control
 * registers. SCKSCR, SCKDIVCR and the oscillator and PLL1 registers give the
 * frequencies of the clock outputs; a module's clock output is 0 Hz while
 * its MSTPCRx bit is 1. The MRAM's and SRAM's wait cycle registers, which
 * the clock set-up needs, only keep their values.
 *
 * Not modelled: the time that the oscillators, PLL1 and the voltage scaling
 * need (they are ready at once), PLL2, the FLL, the low power modes, and
 * the non-secure view of the registers (at 0x07xxxxxx).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/core/resettable.h"
#include "hw/misc/rx74_sysc.h"
#include "migration/vmstate.h"

/* Offsets from 0x87019000 */
REG8(VSCR, 0x014)
    FIELD(VSCR, VSCM, 0, 3)
REG32(SCKDIVCR, 0x020)
    FIELD(SCKDIVCR, PCKD, 0, 4)
    FIELD(SCKDIVCR, PCKB, 8, 4)
    FIELD(SCKDIVCR, PCKA, 12, 4)
    FIELD(SCKDIVCR, ICK, 24, 4)
REG8(SCKSCR, 0x026)
    FIELD(SCKSCR, CKSEL, 0, 3)
REG8(PLLCR, 0x02a)
    FIELD(PLLCR, PLLSTP, 0, 1)
REG8(MOSCCR, 0x032)
    FIELD(MOSCCR, MOSTP, 0, 1)
REG8(MOCOCR, 0x038)
    FIELD(MOCOCR, MCSTP, 0, 1)
REG8(OSCSF, 0x03c)
    FIELD(OSCSF, MOSCSF, 3, 1)
    FIELD(OSCSF, PLLSF, 5, 1)
REG16(PLLCCR2, 0x04c)
    FIELD(PLLCCR2, PLODIVP, 0, 4)
REG32(PLLCCR, 0x0ac)
    FIELD(PLLCCR, PLIDIV, 0, 2)
    FIELD(PLLCCR, PLSRCSEL, 4, 1)
    FIELD(PLLCCR, PLLMULNF, 6, 2)
    FIELD(PLLCCR, PLLMUL, 8, 9)
REG16(PRCR_S, 0x3fa)
    FIELD(PRCR_S, PRC, 0, 8)
    FIELD(PRCR_S, PRKEY, 8, 8)

/* The switchable clocks: a clock source register and its divider */
#define CKSREQ  (1 << 6)
#define CKSRDY  (1 << 7)

#define PRC0    (1 << 0)
#define PRC1    (1 << 1)

#define MOCO_HZ (8 * 1000 * 1000)

typedef struct RX74SyscReg {
    uint16_t offset;
    uint8_t size;
    uint8_t prc;        /* PRCR_S bit that must be 1 for a write */
    uint32_t mask;      /* the writable bits; the others read as 0 */
    uint32_t reset;
} RX74SyscReg;

/*
 * A source and a divider register of a peripheral's clock: the source
 * registers have CKSREQ and CKSRDY.
 */
#define CKDIV(off)  { off, 1, PRC0, 0x0f, 0x00 }
#define CKSEL(off)  { off, 1, PRC0, 0x4f, 0x01 }

static const RX74SyscReg rx74_sysc_regs[] = {
    { A_VSCR,     1, PRC1, 0x07,       0x02 },
    { A_SCKDIVCR, 4, PRC0, 0xffffffff, 0 },
    { 0x024,      2, PRC0, 0xffff,     0 },             /* SCKDIVCR2 */
    { A_SCKSCR,   1, PRC0, 0x07,       0x01 },
    { A_PLLCR,    1, PRC0, 0x01,       0x01 },
    { A_MOSCCR,   1, PRC0, 0x01,       0x01 },
    { A_MOCOCR,   1, PRC0, 0x01,       0 },
    { A_OSCSF,    1, 0,    0,          0 },             /* computed */
    { A_PLLCCR2,  2, PRC0, 0x0fff,     0x0555 },
    CKDIV(0x054), CKSEL(0x055),                         /* SCI */
    CKDIV(0x056), CKSEL(0x057),                         /* SPI */
    CKDIV(0x05a), CKSEL(0x05b),                         /* ADC */
    CKDIV(0x05c), CKSEL(0x05d),                         /* GPT */
    { 0x0a2,      1, PRC0, 0x0f,       0x05 },          /* MOSCWTCR */
    { A_PLLCCR,   4, PRC0, 0x1ffd3,    0x2700 },
    { 0xa50,      1, PRC0, 0x7f,       0x1a },          /* MOMCR */
    { 0xb04,      1, PRC1, 0x03,       0 },             /* PLL1LDOCR */
};

/* MSTPCRA to MSTPCRF; the reserved bits are 1. */
static const uint32_t rx74_mstpcr_reset[RX74_NR_MSTPCR] = {
    0xdfbffffc, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff
};

/* The clocks that the module clocks come from */
enum {
    SRC_PCLKB,
    SRC_PCLKD,
    SRC_ADCCLK,
    NR_SRC
};

static const struct {
    const char *name;
    uint8_t reg;        /* index in mstpcr[] */
    uint8_t bit;
    uint8_t src;
} rx74_mclk[RX74_NR_MCLK] = {
    [RX74_MCLK_CMT0]  = { "cmt0-pck",  5, 15 },
    [RX74_MCLK_CMT1]  = { "cmt1-pck",  5, 14 },
    [RX74_MCLK_CMTW0] = { "cmtw0-pck", 5, 13 },
    [RX74_MCLK_CMTW1] = { "cmtw1-pck", 5, 12 },
    [RX74_MCLK_CAC]   = { "cac-pck",   2, 0 },
    [RX74_MCLK_GPTW]  = { "gptw-gtclk", 4, 31, SRC_PCLKD },
    [RX74_MCLK_ADC]   = { "adc-adclk", 3, 21, SRC_ADCCLK },
    [RX74_MCLK_DAC]   = { "dac-pck",   3, 20 },
    [RX74_MCLK_TEMPS] = { "temps-pck", 3, 22 },
};

static const RX74SyscReg *rx74_sysc_reg(hwaddr offset)
{
    for (int i = 0; i < ARRAY_SIZE(rx74_sysc_regs); i++) {
        if (rx74_sysc_regs[i].offset == offset) {
            return &rx74_sysc_regs[i];
        }
    }
    return NULL;
}

static uint32_t sysc_get(RX74SyscState *s, hwaddr offset)
{
    return ldn_le_p(&s->regs[offset], rx74_sysc_reg(offset)->size);
}

/* Whether the clock source of PLL1 runs: the main clock (not the HOCO) */
static bool pll1_runs(RX74SyscState *s)
{
    return !(sysc_get(s, A_PLLCR) & R_PLLCR_PLLSTP_MASK) &&
           !(sysc_get(s, A_MOSCCR) & R_MOSCCR_MOSTP_MASK) &&
           !(sysc_get(s, A_PLLCCR) & R_PLLCCR_PLSRCSEL_MASK);
}

static uint32_t pll1p_hz(RX74SyscState *s)
{
    /* PLLMULNF: 0, 1/3, 2/3, 1/2, in sixths */
    static const uint8_t nf[4] = { 0, 2, 4, 3 };
    uint32_t ccr = sysc_get(s, A_PLLCCR);
    uint32_t ccr2 = sysc_get(s, A_PLLCCR2);
    uint32_t mul6 = (FIELD_EX32(ccr, PLLCCR, PLLMUL) + 1) * 6 +
                    nf[FIELD_EX32(ccr, PLLCCR, PLLMULNF)];

    if (!pll1_runs(s)) {
        return 0;
    }
    return (uint64_t)s->main_hz * mul6 / 6 /
           (FIELD_EX32(ccr, PLLCCR, PLIDIV) + 1) /
           (FIELD_EX32(ccr2, PLLCCR2, PLODIVP) + 1);
}

/* A divider of SCKDIVCR; 0 for a code that must not be set */
static uint32_t sckdiv(uint32_t code)
{
    static const uint8_t div[16] = {
        1, 2, 4, 8, 16, 32, 64, 0, 3, 6, 12, 24
    };

    return div[code];
}

static uint32_t divided(uint32_t hz, uint32_t code)
{
    uint32_t div = sckdiv(code);

    if (!div) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rx74_sysc: reserved clock divider %u\n", code);
        return 0;
    }
    return hz / div;
}

/* ADCCLK from ADCCKCR and ADCCKDIVCR */
static uint32_t adcclk_hz(RX74SyscState *s, uint32_t moco, uint32_t mosc,
                          uint32_t pll1p)
{
    static const uint8_t div[16] = { 1, 2, 4, 6, 8, 0, 0, 10, 16, 32 };
    uint32_t sel = sysc_get(s, 0x05b) & 0x0f;
    uint32_t code = sysc_get(s, 0x05a);
    uint32_t hz;

    if (sysc_get(s, 0x05b) & CKSREQ) {
        /* Stopped for a switch of the source or the divider */
        return 0;
    }
    switch (sel) {
    case 1:
        hz = moco;
        break;
    case 3:
        hz = mosc;
        break;
    case 5:
        hz = pll1p;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "rx74_sysc: ADCCLK source %u\n", sel);
        return 0;
    }
    if (!div[code]) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rx74_sysc: reserved ADCCLK divider %u\n", code);
        return 0;
    }
    return hz / div[code];
}

static void rx74_sysc_update_clocks(RX74SyscState *s)
{
    uint32_t div = sysc_get(s, A_SCKDIVCR);
    uint32_t mosc = sysc_get(s, A_MOSCCR) & R_MOSCCR_MOSTP_MASK ?
                    0 : s->main_hz;
    uint32_t moco = sysc_get(s, A_MOCOCR) & R_MOCOCR_MCSTP_MASK ? 0 : MOCO_HZ;
    uint32_t pll1p = pll1p_hz(s);
    uint32_t sys, src[NR_SRC];

    switch (sysc_get(s, A_SCKSCR)) {
    case 1:
        sys = moco;
        break;
    case 3:
        sys = mosc;
        break;
    case 5:
        sys = pll1p;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "rx74_sysc: system clock source %u\n",
                      sysc_get(s, A_SCKSCR));
        sys = 0;
        break;
    }
    src[SRC_PCLKB] = divided(sys, FIELD_EX32(div, SCKDIVCR, PCKB));
    src[SRC_PCLKD] = divided(sys, FIELD_EX32(div, SCKDIVCR, PCKD));
    src[SRC_ADCCLK] = adcclk_hz(s, moco, mosc, pll1p);

    clock_update_hz(s->mosc, mosc);
    clock_update_hz(s->moco, moco);
    clock_update_hz(s->pll1p, pll1p);
    clock_update_hz(s->iclk, divided(sys, FIELD_EX32(div, SCKDIVCR, ICK)));
    clock_update_hz(s->pclka, divided(sys, FIELD_EX32(div, SCKDIVCR, PCKA)));
    clock_update_hz(s->pclkb, src[SRC_PCLKB]);
    clock_update_hz(s->pclkd, src[SRC_PCLKD]);
    for (int i = 0; i < RX74_NR_MCLK; i++) {
        bool stop = s->mstpcr[rx74_mclk[i].reg] & (1u << rx74_mclk[i].bit);

        clock_update_hz(s->mclk[i], stop ? 0 : src[rx74_mclk[i].src]);
    }
}

static uint64_t rx74_sysc_read(void *opaque, hwaddr offset, unsigned size)
{
    RX74SyscState *s = opaque;
    const RX74SyscReg *r;

    if (offset == A_PRCR_S && size == 2) {
        return lduw_le_p(&s->regs[A_PRCR_S]);
    }
    r = rx74_sysc_reg(offset);
    if (!r || r->size != size) {
        qemu_log_mask(LOG_UNIMP, "rx74_sysc: %u-byte read at 0x%" HWADDR_PRIX
                                 " not implemented\n", size, offset);
        return 0;
    }
    if (offset == A_OSCSF) {
        uint32_t v = 0;

        v = FIELD_DP32(v, OSCSF, MOSCSF,
                       !(sysc_get(s, A_MOSCCR) & R_MOSCCR_MOSTP_MASK));
        return FIELD_DP32(v, OSCSF, PLLSF, pll1_runs(s));
    }
    return ldn_le_p(&s->regs[offset], size);
}

static void rx74_sysc_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    RX74SyscState *s = opaque;
    const RX74SyscReg *r;

    if (offset == A_PRCR_S && size == 2) {
        /* PRC0, PRC1, PRC3 to PRC5; PRKEY reads as 0. */
        if (FIELD_EX32(val, PRCR_S, PRKEY) == 0xa5) {
            stw_le_p(&s->regs[A_PRCR_S], val & 0x3b);
        }
        return;
    }
    r = rx74_sysc_reg(offset);
    if (!r || r->size != size) {
        qemu_log_mask(LOG_UNIMP, "rx74_sysc: %u-byte write at 0x%" HWADDR_PRIX
                                 " not implemented\n", size, offset);
        return;
    }
    if (r->prc & ~s->regs[A_PRCR_S]) {
        qemu_log_mask(LOG_GUEST_ERROR, "rx74_sysc: write to 0x%" HWADDR_PRIX
                                       " while PRCR_S protects it\n", offset);
        return;
    }
    val &= r->mask;
    if (r->mask == 0x4f) {
        /* The clock is stopped for the switch as soon as CKSREQ is 1. */
        val |= val & CKSREQ ? CKSRDY : 0;
    }
    stn_le_p(&s->regs[offset], size, val);
    rx74_sysc_update_clocks(s);
}

static const MemoryRegionOps rx74_sysc_ops = {
    .read = rx74_sysc_read,
    .write = rx74_sysc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t rx74_mstp_read(void *opaque, hwaddr offset, unsigned size)
{
    RX74SyscState *s = opaque;

    return s->mstpcr[offset / 4];
}

static void rx74_mstp_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    RX74SyscState *s = opaque;

    s->mstpcr[offset / 4] = val;
    rx74_sysc_update_clocks(s);
}

static const MemoryRegionOps rx74_mstp_ops = {
    .read = rx74_mstp_read,
    .write = rx74_mstp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* MRCFREQ and MREFREQ: written with a key in the upper byte */
static uint64_t rx74_mram_read(void *opaque, hwaddr offset, unsigned size)
{
    RX74SyscState *s = opaque;

    return offset == 0 ? s->mrcfreq : s->mrefreq;
}

static void rx74_mram_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    RX74SyscState *s = opaque;

    if (offset == 0 && val >> 24 == 0x1e) {
        s->mrcfreq = val & 0x1ff;
    } else if (offset == 4 && val >> 24 == 0xe1) {
        s->mrefreq = val & 0xff;
    }
}

static const MemoryRegionOps rx74_mram_ops = {
    .read = rx74_mram_read,
    .write = rx74_mram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* SRAMPRCR_S (16 bits, at 0) and SRAMWTSC (8 bits, at 8) */
static uint64_t rx74_sram_read(void *opaque, hwaddr offset, unsigned size)
{
    RX74SyscState *s = opaque;

    if (offset == 0 && size == 2) {
        return s->sramprcr;
    }
    if (offset == 8 && size == 1) {
        return s->sramwtsc;
    }
    qemu_log_mask(LOG_UNIMP, "rx74_sysc: SRAM read at 0x%" HWADDR_PRIX
                             " not implemented\n", offset);
    return 0;
}

static void rx74_sram_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    RX74SyscState *s = opaque;

    if (offset == 0 && size == 2) {
        if (val >> 8 == 0xa5) {
            s->sramprcr = val & 1;
        }
    } else if (offset == 8 && size == 1) {
        if (s->sramprcr & 1) {
            s->sramwtsc = val & 1;
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "rx74_sysc: SRAM write at 0x%" HWADDR_PRIX
                                 " not implemented\n", offset);
    }
}

static const MemoryRegionOps rx74_sram_ops = {
    .read = rx74_sram_read,
    .write = rx74_sram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void rx74_sysc_reset_enter(Object *obj, ResetType type)
{
    RX74SyscState *s = RX74_SYSC(obj);

    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < ARRAY_SIZE(rx74_sysc_regs); i++) {
        const RX74SyscReg *r = &rx74_sysc_regs[i];

        stn_le_p(&s->regs[r->offset], r->size, r->reset);
    }
    memcpy(s->mstpcr, rx74_mstpcr_reset, sizeof(s->mstpcr));
    s->mrcfreq = 0x0a;
    s->mrefreq = 0x0a;
    s->sramprcr = 0;
    s->sramwtsc = 0;
}

static void rx74_sysc_reset_hold(Object *obj, ResetType type)
{
    rx74_sysc_update_clocks(RX74_SYSC(obj));
}

static void rx74_sysc_init(Object *obj)
{
    RX74SyscState *s = RX74_SYSC(obj);
    DeviceState *dev = DEVICE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->sysc, obj, &rx74_sysc_ops, s,
                          "rx74-sysc", RX74_SYSC_SIZE);
    memory_region_init_io(&s->mstp, obj, &rx74_mstp_ops, s,
                          "rx74-mstp", 4 * RX74_NR_MSTPCR);
    memory_region_init_io(&s->mram, obj, &rx74_mram_ops, s,
                          "rx74-mram-freq", 8);
    memory_region_init_io(&s->sram, obj, &rx74_sram_ops, s,
                          "rx74-sram-ctrl", 0x10);
    sysbus_init_mmio(sbd, &s->sysc);
    sysbus_init_mmio(sbd, &s->mstp);
    sysbus_init_mmio(sbd, &s->mram);
    sysbus_init_mmio(sbd, &s->sram);

    s->mosc = qdev_init_clock_out(dev, "mosc");
    s->moco = qdev_init_clock_out(dev, "moco");
    s->pll1p = qdev_init_clock_out(dev, "pll1p");
    s->iclk = qdev_init_clock_out(dev, "iclk");
    s->pclka = qdev_init_clock_out(dev, "pclka");
    s->pclkb = qdev_init_clock_out(dev, "pclkb");
    s->pclkd = qdev_init_clock_out(dev, "pclkd");
    for (int i = 0; i < RX74_NR_MCLK; i++) {
        s->mclk[i] = qdev_init_clock_out(dev, rx74_mclk[i].name);
    }
}

static const VMStateDescription vmstate_rx74_sysc = {
    .name = TYPE_RX74_SYSC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, RX74SyscState, RX74_SYSC_SIZE),
        VMSTATE_UINT32_ARRAY(mstpcr, RX74SyscState, RX74_NR_MSTPCR),
        VMSTATE_UINT32(mrcfreq, RX74SyscState),
        VMSTATE_UINT32(mrefreq, RX74SyscState),
        VMSTATE_UINT16(sramprcr, RX74SyscState),
        VMSTATE_UINT8(sramwtsc, RX74SyscState),
        VMSTATE_CLOCK(mosc, RX74SyscState),
        VMSTATE_CLOCK(moco, RX74SyscState),
        VMSTATE_CLOCK(pll1p, RX74SyscState),
        VMSTATE_CLOCK(iclk, RX74SyscState),
        VMSTATE_CLOCK(pclka, RX74SyscState),
        VMSTATE_CLOCK(pclkb, RX74SyscState),
        VMSTATE_CLOCK(pclkd, RX74SyscState),
        VMSTATE_ARRAY_CLOCK(mclk, RX74SyscState, RX74_NR_MCLK),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rx74_sysc_properties[] = {
    /* The crystal or external clock on EXTAL */
    DEFINE_PROP_UINT32("main-frequency-hz", RX74SyscState, main_hz, 24000000),
};

static void rx74_sysc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_rx74_sysc;
    dc->desc = "RX74 clock generation, module stop and register protection";
    rc->phases.enter = rx74_sysc_reset_enter;
    rc->phases.hold = rx74_sysc_reset_hold;
    device_class_set_props(dc, rx74_sysc_properties);
}

static const TypeInfo rx74_sysc_types[] = {
    {
        .name = TYPE_RX74_SYSC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RX74SyscState),
        .instance_init = rx74_sysc_init,
        .class_init = rx74_sysc_class_init,
    }
};

DEFINE_TYPES(rx74_sysc_types)
