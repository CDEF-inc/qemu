/*
 * RX74M / RX74N temperature sensor (TEMPS)
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 64
 *
 * TSCR, and the calibration data TSCDR (125 °C) and TSCDR2 (-40 °C) as the
 * second MMIO region. The output voltage lies on the line through the two
 * calibration points (V = 3.3 V * TSCDR / 4096) at the "temperature"
 * property (m°C, settable with qom-set). The defaults are the values of an
 * EK-RX74M board: TSCDR 1382, TSCDR2 830, 25 °C. Not modelled: the time
 * the sensor takes to settle after TSEN.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/misc/rx74_temps.h"
#include "migration/vmstate.h"

REG8(TSCR, 0)
    FIELD(TSCR, TSOE, 4, 1)
    FIELD(TSCR, TSEN, 7, 1)
REG32(TSCDR, 0)
REG32(TSCDR2, 4)

#define AVCC_UV         3300000

uint32_t rx74_temps_output_uv(RX74TempsState *s)
{
    int64_t v40 = (int64_t)AVCC_UV * s->tscdr2 / 4096;
    int64_t v125 = (int64_t)AVCC_UV * s->tscdr / 4096;
    int64_t v;

    if (!clock_get_hz(s->pclk) ||
        (s->tscr & (R_TSCR_TSEN_MASK | R_TSCR_TSOE_MASK)) !=
        (R_TSCR_TSEN_MASK | R_TSCR_TSOE_MASK)) {
        return 0;
    }
    v = v40 + (v125 - v40) * ((int64_t)s->temperature + 40000) / 165000;
    return MAX(v, 0);
}

static uint64_t temps_read(void *opaque, hwaddr addr, unsigned size)
{
    RX74TempsState *s = opaque;

    if (!clock_get_hz(s->pclk)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rx74_temps: TSCR read while the module is stopped\n");
        return 0;
    }
    return s->tscr;
}

static void temps_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    RX74TempsState *s = opaque;

    if (!clock_get_hz(s->pclk)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rx74_temps: TSCR written while the module is "
                      "stopped\n");
        return;
    }
    s->tscr = val & (R_TSCR_TSEN_MASK | R_TSCR_TSOE_MASK);
}

static const MemoryRegionOps temps_ops = {
    .read = temps_read,
    .write = temps_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 1,
};

static uint64_t temps_cal_read(void *opaque, hwaddr addr, unsigned size)
{
    RX74TempsState *s = opaque;

    return addr == A_TSCDR ? s->tscdr : s->tscdr2;
}

static void temps_cal_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "rx74_temps: write to the read-only TSCDR%s\n",
                  addr == A_TSCDR ? "" : "2");
}

static const MemoryRegionOps temps_cal_ops = {
    .read = temps_cal_read,
    .write = temps_cal_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void temps_get_temperature(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    visit_type_int32(v, name, &RX74_TEMPS(obj)->temperature, errp);
}

static void temps_set_temperature(Object *obj, Visitor *v, const char *name,
                                  void *opaque, Error **errp)
{
    int32_t t;

    if (!visit_type_int32(v, name, &t, errp)) {
        return;
    }
    if (t < -273150) {
        error_setg(errp, "rx74-temps: %d m°C is below absolute zero", t);
        return;
    }
    RX74_TEMPS(obj)->temperature = t;
}

static void temps_reset_hold(Object *obj, ResetType type)
{
    RX74_TEMPS(obj)->tscr = 0;
}

static void temps_init(Object *obj)
{
    RX74TempsState *s = RX74_TEMPS(obj);

    memory_region_init_io(&s->iomem, obj, &temps_ops, s, TYPE_RX74_TEMPS,
                          1);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    memory_region_init_io(&s->cal, obj, &temps_cal_ops, s, "rx74-tscdr", 8);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->cal);
    s->pclk = qdev_init_clock_in(DEVICE(obj), "pclk", NULL, NULL, 0);
    s->temperature = 25000;
    object_property_add(obj, "temperature", "int32", temps_get_temperature,
                        temps_set_temperature, NULL, NULL);
}

static const VMStateDescription vmstate_temps = {
    .name = TYPE_RX74_TEMPS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(pclk, RX74TempsState),
        VMSTATE_UINT8(tscr, RX74TempsState),
        VMSTATE_INT32(temperature, RX74TempsState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property temps_properties[] = {
    DEFINE_PROP_UINT32("tscdr", RX74TempsState, tscdr, 1382),
    DEFINE_PROP_UINT32("tscdr2", RX74TempsState, tscdr2, 830),
};

static void temps_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->vmsd = &vmstate_temps;
    dc->desc = "RX74 temperature sensor";
    rc->phases.hold = temps_reset_hold;
    device_class_set_props(dc, temps_properties);
}

static const TypeInfo temps_types[] = {
    {
        .name = TYPE_RX74_TEMPS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RX74TempsState),
        .instance_init = temps_init,
        .class_init = temps_class_init,
    }
};

DEFINE_TYPES(temps_types)
