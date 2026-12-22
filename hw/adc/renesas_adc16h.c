/*
 * Renesas 16-bit A/D converter (ADC16H) of the RX74M / RX74N
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 62
 *
 * A/D converter unit 0 in the SAR mode, started by software (ADSTRn): the
 * virtual channels (ADCHCRn) of a scan group (ADSGER) are converted one
 * after another, each taking its sampling states (ADSSTRn) and conversion
 * states (ADCNVSTR) of ADCLK. Then the results are in ADDRn / ADEXDRn in
 * the format of ADDOPCRCn (16, 14, 12 or 10 bits, signed or unsigned) and
 * ADSCANENDSR.SCENDFn is set. The calibration (ADCALSTR) ends without an
 * error after CAL_NS.
 *
 * The channels: AN000 to AN035 (single-ended or differential to 0 V)
 * from the properties "an0-uv" to "an35-uv" (microvolts, settable with
 * qom-set), the self-diagnosis voltages of unit 0 (ADSGDCRn.DIAGVAL: 0,
 * -VREFH0, +VREFH0), the temperature sensor, the internal reference
 * (0.8 V while ADREFCR.VDE is 1) and the internal outputs of the D/A
 * converter channels. The settings that have no effect here read back as
 * written.
 *
 * Not modelled: units 1 and 2, the oversampling and hybrid modes, the
 * hardware triggers, interrupts and DMA, the data operations of ADDOPCRAn
 * / ADDOPCRBn (averaging, gain, offset, limits, comparison), the FIFOs,
 * the sample-and-hold circuits, VBATT and the conversion errors.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/adc/renesas_adc16h.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"

REG32(ADCLKENR, 0x000)
    FIELD(ADCLKENR, CLKEN, 0, 1)
REG32(ADCLKSR, 0x004)
REG32(ADSGER, 0x048)
REG32(ADSGDCR0, 0x200)
    FIELD(ADSGDCR, DIAGVAL, 0, 3)
REG32(ADSSTR0, 0x240)
REG32(ADCNVSTR, 0x260)
REG32(ADREFCR, 0x320)
    FIELD(ADREFCR, VDE, 0, 1)
REG32(ADCHCR0, 0x600)
    FIELD(ADCHCR, SGSEL, 0, 5)
    FIELD(ADCHCR, CNVCS, 8, 7)
    FIELD(ADCHCR, AINMD, 15, 1)
    FIELD(ADCHCR, SSTSEL, 16, 4)
REG32(ADDOPCRC0, 0x60c)
    FIELD(ADDOPCRC, ADPRC, 16, 2)
    FIELD(ADDOPCRC, SIGNSEL, 20, 1)
REG32(ADCALSTR, 0xc00)
REG32(ADSYSTR, 0xc10)
REG32(ADSTR0, 0xc20)
REG32(ADSTOPR, 0xc60)
REG32(ADSR, 0xc80)
    FIELD(ADSR, ADACT0, 0, 1)
    FIELD(ADSR, CALACT0, 16, 1)
REG32(ADERSR, 0xc88)
REG32(ADERSCR, 0xc8c)
REG32(ADCALENDSR, 0xc98)
REG32(ADCALENDSCR, 0xc9c)
REG32(ADSCANENDSR, 0xd50)
REG32(ADSCANENDSCR, 0xd54)
REG32(ADDR0, 0x2000)
    FIELD(ADDR, ERR, 31, 1)
REG32(ADEXDR0, 0x2180)

#define NR_GROUPS       12
#define NR_VCH          50
/* Virtual channels per scan group in the SAR mode */
#define MAX_GROUP_VCH   ADC16H_MAX_SCAN
#define REG(s, a)       ((s)->regs[(a) / 4])
#define ADCHCR(s, m)    REG(s, A_ADCHCR0 + 0x10 * (m))
#define ADDOPCRC(s, m)  REG(s, A_ADDOPCRC0 + 0x10 * (m))

/* The channels of ADCHCRn.CNVCS beyond AN035 */
#define CNVCS_DIAG0     0x60
#define CNVCS_TEMP      0x64
#define CNVCS_VREF      0x65
#define CNVCS_DA0       0x68
#define CNVCS_DA1       0x69

#define BUSY_IDLE       (-1)
#define BUSY_CAL        (-2)
/* How long the calibration takes */
#define CAL_NS          (100 * SCALE_US)
/* The internal reference voltage (typical) */
#define VREF_INT_UV     800000

static bool adc_clock_runs(RenesasADC16HState *s)
{
    return (REG(s, A_ADCLKENR) & R_ADCLKENR_CLKEN_MASK) &&
           clock_get_hz(s->adclk);
}

/* The states of sampling state table t */
static uint32_t adc_sampling_states(RenesasADC16HState *s, unsigned t)
{
    return REG(s, A_ADSSTR0 + 4 * (t / 2)) >> (16 * (t % 2)) & 0x3ff;
}

/*
 * The result code of `uv` microvolts (from -VREFH0 to VREFH0 for a
 * differential input), in the format of virtual channel m
 */
static uint32_t adc_code(RenesasADC16HState *s, int m, int64_t uv,
                         bool differential)
{
    uint32_t fmt = ADDOPCRC(s, m);
    int bits = 16 - 2 * FIELD_EX32(fmt, ADDOPCRC, ADPRC);
    int64_t vref = s->vref_uv;
    int64_t code, lo, hi;

    if (FIELD_EX32(fmt, ADDOPCRC, SIGNSEL)) {
        /* unsigned; a differential input in offset binary */
        lo = 0;
        hi = (1 << bits) - 1;
        code = differential ? (uv + vref) * (1 << (bits - 1)) / vref :
                              uv * (1 << bits) / vref;
    } else {
        lo = -(1 << (bits - 1));
        hi = (1 << (bits - 1)) - 1;
        code = uv * (1 << (bits - 1)) / vref;
    }
    return (uint16_t)MIN(MAX(code, lo), hi);
}

/* Converts virtual channel m of scan group g into its data register. */
static void adc_convert(RenesasADC16HState *s, int g, int m)
{
    uint32_t chcr = ADCHCR(s, m);
    unsigned cnvcs = FIELD_EX32(chcr, ADCHCR, CNVCS);
    bool differential = FIELD_EX32(chcr, ADCHCR, AINMD);
    uint32_t *dst;
    int64_t uv;

    if (cnvcs < ADC16H_NR_AN) {
        dst = &s->addr[cnvcs];
        uv = s->an_uv[cnvcs];
    } else if (cnvcs >= CNVCS_DIAG0 &&
               cnvcs < CNVCS_DIAG0 + ADC16H_NR_EXDR) {
        dst = &s->exdr[cnvcs - CNVCS_DIAG0];
        switch (cnvcs) {
        case CNVCS_DIAG0:
            switch (FIELD_EX32(REG(s, A_ADSGDCR0 + 4 * g), ADSGDCR,
                               DIAGVAL)) {
            case 4:
                uv = 0;
                break;
            case 5:
                uv = -(int64_t)s->vref_uv;
                break;
            case 6:
                uv = s->vref_uv;
                break;
            default:
                qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: "
                              "self-diagnosis with ADSGDCR%d.DIAGVAL = %u\n",
                              g, FIELD_EX32(REG(s, A_ADSGDCR0 + 4 * g),
                                            ADSGDCR, DIAGVAL));
                *dst = R_ADDR_ERR_MASK;
                return;
            }
            break;
        case CNVCS_TEMP:
            uv = s->temps ? rx74_temps_output_uv(s->temps) : 0;
            break;
        case CNVCS_VREF:
            uv = REG(s, A_ADREFCR) & R_ADREFCR_VDE_MASK ? VREF_INT_UV : 0;
            break;
        case CNVCS_DA0:
        case CNVCS_DA1:
            uv = s->dac ? renesas_dac12_internal_uv(s->dac,
                                                    cnvcs - CNVCS_DA0,
                                                    s->vref_uv) : 0;
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "renesas_adc16h: channel 0x%x not "
                          "implemented\n", cnvcs);
            *dst = R_ADDR_ERR_MASK;
            return;
        }
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: ADCHCR%d: no "
                      "channel 0x%x\n", m, cnvcs);
        return;
    }
    *dst = adc_code(s, m, uv, differential);
}

/* The virtual channels of scan group g, in order; their number */
static int adc_group_channels(RenesasADC16HState *s, int g,
                              int vch[MAX_GROUP_VCH])
{
    int n = 0;

    for (int m = 0; m < NR_VCH; m++) {
        if (FIELD_EX32(ADCHCR(s, m), ADCHCR, SGSEL) != g + 1) {
            continue;
        }
        if (n == MAX_GROUP_VCH) {
            qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: more than %d "
                          "channels in scan group %d\n", MAX_GROUP_VCH, g);
            break;
        }
        vch[n++] = m;
    }
    return n;
}

/* Schedules the end of the conversion of the scan's current channel */
static void adc_schedule_channel(RenesasADC16HState *s)
{
    int m = s->scan_vch[s->scan_pos];
    uint64_t states = adc_sampling_states(s, FIELD_EX32(ADCHCR(s, m),
                                                        ADCHCR, SSTSEL)) +
                      (REG(s, A_ADCNVSTR) & 0xff);

    timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              muldiv64(states, NANOSECONDS_PER_SECOND,
                       clock_get_hz(s->adclk)));
}

static void adc_start_scan(RenesasADC16HState *s, int g)
{
    int vch[MAX_GROUP_VCH];
    int n;

    if (!(REG(s, A_ADSGER) & (1u << g))) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: ADSTR%d with scan "
                      "group %d disabled\n", g, g);
        return;
    }
    if (!adc_clock_runs(s) || s->busy != BUSY_IDLE) {
        qemu_log_mask(LOG_UNIMP, "renesas_adc16h: ADSTR%d while %s\n", g,
                      adc_clock_runs(s) ? "busy (no queueing)" :
                                          "ADCLK is stopped");
        return;
    }
    n = adc_group_channels(s, g, vch);
    s->busy = g;
    s->adsr |= R_ADSR_ADACT0_MASK;
    if (!n) {
        /* Nothing to convert: the scan ends at once. */
        s->adsr &= ~R_ADSR_ADACT0_MASK;
        s->adscanendsr |= 1u << g;
        s->busy = BUSY_IDLE;
        return;
    }
    for (int i = 0; i < n; i++) {
        s->scan_vch[i] = vch[i];
    }
    s->scan_n = n;
    s->scan_pos = 0;
    adc_schedule_channel(s);
}

static void adc_start_calibration(RenesasADC16HState *s, uint32_t val)
{
    if (val & ~7u) {
        qemu_log_mask(LOG_UNIMP, "renesas_adc16h: calibration of units 1 "
                      "and 2 not implemented\n");
    }
    if (!(val & 7)) {
        return;
    }
    if (!adc_clock_runs(s) || s->busy != BUSY_IDLE) {
        qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: ADCALSTR while %s\n",
                      adc_clock_runs(s) ? "busy" : "ADCLK is stopped");
        return;
    }
    s->busy = BUSY_CAL;
    s->adsr |= R_ADSR_CALACT0_MASK;
    timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CAL_NS);
}

static void adc_timer(void *opaque)
{
    RenesasADC16HState *s = opaque;
    int g = s->busy;

    if (g == BUSY_CAL) {
        s->adsr &= ~R_ADSR_CALACT0_MASK;
        s->adcalendsr |= 1;
    } else if (g >= 0) {
        /* Each channel takes its input when its own conversion ends. */
        adc_convert(s, g, s->scan_vch[s->scan_pos]);
        if (++s->scan_pos < s->scan_n) {
            adc_schedule_channel(s);
            return;
        }
        s->adsr &= ~R_ADSR_ADACT0_MASK;
        s->adscanendsr |= 1u << g;
    }
    s->busy = BUSY_IDLE;
}

/* Stops what unit 0 does, as ADSTOPR or a module stop */
static void adc_stop(RenesasADC16HState *s)
{
    timer_del(&s->timer);
    s->busy = BUSY_IDLE;
    s->adsr = 0;
}

static bool adc_stopped(RenesasADC16HState *s, hwaddr addr)
{
    if (clock_get_hz(s->adclk)) {
        return false;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: access at 0x%" HWADDR_PRIX
                  " while the module is stopped\n", addr);
    return true;
}

static uint64_t adc_read(void *opaque, hwaddr addr, unsigned size)
{
    RenesasADC16HState *s = opaque;

    if (adc_stopped(s, addr)) {
        return 0;
    }
    if (addr >= A_ADDR0 && addr < A_ADDR0 + 4 * ADC16H_NR_AN) {
        return s->addr[(addr - A_ADDR0) / 4];
    }
    if (addr >= A_ADEXDR0 && addr < A_ADEXDR0 + 4 * ADC16H_NR_EXDR) {
        return s->exdr[(addr - A_ADEXDR0) / 4];
    }
    switch (addr) {
    case A_ADCLKSR:
        return adc_clock_runs(s);
    case A_ADSR:
        return s->adsr;
    case A_ADERSR:
        return s->adersr;
    case A_ADCALENDSR:
        return s->adcalendsr;
    case A_ADSCANENDSR:
        return s->adscanendsr;
    case A_ADCALSTR:
    case A_ADSYSTR:
    case A_ADSTR0 ... A_ADSTR0 + 4 * (NR_GROUPS - 1):
    case A_ADSTOPR:
    case A_ADERSCR:
    case A_ADCALENDSCR:
    case A_ADSCANENDSCR:
        return 0;
    }
    if (addr < 4 * ADC16H_NR_REGS) {
        return s->regs[addr / 4];
    }
    qemu_log_mask(LOG_UNIMP, "renesas_adc16h: read at 0x%" HWADDR_PRIX
                  " not implemented\n", addr);
    return 0;
}

static void adc_write(void *opaque, hwaddr addr, uint64_t val,
                      unsigned size)
{
    RenesasADC16HState *s = opaque;

    if (adc_stopped(s, addr)) {
        return;
    }
    switch (addr) {
    case A_ADCLKSR:
    case A_ADSR:
    case A_ADERSR:
    case A_ADCALENDSR:
    case A_ADSCANENDSR:
        return;
    case A_ADCALSTR:
        adc_start_calibration(s, val);
        return;
    case A_ADSYSTR:
        for (int g = 0; g < NR_GROUPS; g++) {
            if (val & (1u << g)) {
                adc_start_scan(s, g);
            }
        }
        return;
    case A_ADSTR0 ... A_ADSTR0 + 4 * (NR_GROUPS - 1):
        if (val & 1) {
            adc_start_scan(s, (addr - A_ADSTR0) / 4);
        }
        return;
    case A_ADSTOPR:
        if (val & 1) {
            adc_stop(s);
        }
        return;
    case A_ADERSCR:
        s->adersr &= ~val;
        return;
    case A_ADCALENDSCR:
        s->adcalendsr &= ~val;
        return;
    case A_ADSCANENDSCR:
        s->adscanendsr &= ~val;
        return;
    }
    if (addr < 4 * ADC16H_NR_REGS) {
        s->regs[addr / 4] = val;
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "renesas_adc16h: write at 0x%" HWADDR_PRIX
                  "\n", addr);
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read,
    .write = adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void adc_clock_update(void *opaque, ClockEvent event)
{
    RenesasADC16HState *s = opaque;

    if (!clock_get_hz(s->adclk)) {
        adc_stop(s);
    }
}

static void adc_reset_hold(Object *obj, ResetType type)
{
    RenesasADC16HState *s = RENESAS_ADC16H(obj);

    adc_stop(s);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->addr, 0, sizeof(s->addr));
    memset(s->exdr, 0, sizeof(s->exdr));
    s->adersr = 0;
    s->adcalendsr = 0;
    s->adscanendsr = 0;
}

static void adc_init(Object *obj)
{
    RenesasADC16HState *s = RENESAS_ADC16H(obj);

    memory_region_init_io(&s->iomem, obj, &adc_ops, s, TYPE_RENESAS_ADC16H,
                          ADC16H_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    s->adclk = qdev_init_clock_in(DEVICE(obj), "adclk", adc_clock_update, s,
                                  ClockUpdate);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, adc_timer, s);
    s->busy = BUSY_IDLE;
    for (int i = 0; i < ADC16H_NR_AN; i++) {
        g_autofree char *name = g_strdup_printf("an%d-uv", i);

        object_property_add_uint32_ptr(obj, name, &s->an_uv[i],
                                       OBJ_PROP_FLAG_READWRITE);
    }
}

static const VMStateDescription vmstate_adc = {
    .name = TYPE_RENESAS_ADC16H,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(adclk, RenesasADC16HState),
        VMSTATE_TIMER(timer, RenesasADC16HState),
        VMSTATE_UINT32_ARRAY(regs, RenesasADC16HState, ADC16H_NR_REGS),
        VMSTATE_UINT32_ARRAY(addr, RenesasADC16HState, ADC16H_NR_AN),
        VMSTATE_UINT32_ARRAY(exdr, RenesasADC16HState, ADC16H_NR_EXDR),
        VMSTATE_UINT32(adsr, RenesasADC16HState),
        VMSTATE_UINT32(adersr, RenesasADC16HState),
        VMSTATE_UINT32(adcalendsr, RenesasADC16HState),
        VMSTATE_UINT32(adscanendsr, RenesasADC16HState),
        VMSTATE_INT32(busy, RenesasADC16HState),
        VMSTATE_UINT8_ARRAY(scan_vch, RenesasADC16HState, ADC16H_MAX_SCAN),
        VMSTATE_UINT8(scan_n, RenesasADC16HState),
        VMSTATE_UINT8(scan_pos, RenesasADC16HState),
        VMSTATE_UINT32_ARRAY(an_uv, RenesasADC16HState, ADC16H_NR_AN),
        VMSTATE_END_OF_LIST()
    }
};

static const Property adc_properties[] = {
    DEFINE_PROP_UINT32("vref-uv", RenesasADC16HState, vref_uv, 3300000),
    DEFINE_PROP_LINK("dac", RenesasADC16HState, dac, TYPE_RENESAS_DAC12,
                     RenesasDAC12State *),
    DEFINE_PROP_LINK("temps", RenesasADC16HState, temps, TYPE_RX74_TEMPS,
                     RX74TempsState *),
};

static void adc_realize(DeviceState *dev, Error **errp)
{
    RenesasADC16HState *s = RENESAS_ADC16H(dev);

    if (!s->vref_uv) {
        error_setg(errp, "renesas-adc16h: vref-uv must not be 0");
    }
}

static void adc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = adc_realize;
    dc->vmsd = &vmstate_adc;
    dc->desc = "Renesas 16-bit A/D converter (ADC16H)";
    rc->phases.hold = adc_reset_hold;
    device_class_set_props(dc, adc_properties);
}

static const TypeInfo adc_types[] = {
    {
        .name = TYPE_RENESAS_ADC16H,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RenesasADC16HState),
        .instance_init = adc_init,
        .class_init = adc_class_init,
    }
};

DEFINE_TYPES(adc_types)
