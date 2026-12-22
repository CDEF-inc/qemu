/*
 * RX74M / RX74N temperature sensor (TEMPS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RX74_TEMPS_H
#define HW_MISC_RX74_TEMPS_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX74_TEMPS "rx74-temps"
OBJECT_DECLARE_SIMPLE_TYPE(RX74TempsState, RX74_TEMPS)

struct RX74TempsState {
    SysBusDevice parent_obj;

    /* TSCR; the calibration data TSCDR and TSCDR2 (read-only MRAM) */
    MemoryRegion iomem;
    MemoryRegion cal;
    /* The bus clock, 0 Hz while the module is stopped */
    Clock *pclk;

    uint8_t tscr;
    /* The 12-bit A/D values at 125 °C and -40 °C (AVCC0 = 3.3 V) */
    uint32_t tscdr;
    uint32_t tscdr2;
    /* The chip's temperature, in m°C */
    int32_t temperature;
};

/* The voltage to the A/D converter in microvolts; 0 unless TSEN and TSOE */
uint32_t rx74_temps_output_uv(RX74TempsState *s);

#endif /* HW_MISC_RX74_TEMPS_H */
