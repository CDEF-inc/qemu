/*
 * Renesas 16-bit A/D converter (ADC16H) of the RX74M / RX74N
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ADC_RENESAS_ADC16H_H
#define HW_ADC_RENESAS_ADC16H_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "hw/misc/renesas_dac12.h"
#include "hw/misc/rx74_temps.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RENESAS_ADC16H "renesas-adc16h"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasADC16HState, RENESAS_ADC16H)

#define ADC16H_SIZE     0x2400
/* The settings, 0x000 to 0xdff */
#define ADC16H_NR_REGS  (0xe00 / 4)
#define ADC16H_NR_AN    36      /* AN000 to AN035 */
#define ADC16H_NR_EXDR  19      /* ADEXDR0 to ADEXDR18 */
#define ADC16H_MAX_SCAN 8       /* virtual channels in a scan group */

struct RenesasADC16HState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    /* ADCLK = ADCCLK, 0 Hz while the module is stopped */
    Clock *adclk;
    QEMUTimer timer;
    RenesasDAC12State *dac;
    RX74TempsState *temps;

    uint32_t regs[ADC16H_NR_REGS];
    uint32_t addr[ADC16H_NR_AN];
    uint32_t exdr[ADC16H_NR_EXDR];
    uint32_t adsr;
    uint32_t adersr;
    uint32_t adcalendsr;
    uint32_t adscanendsr;
    /* The scan group that unit 0 converts, idle (-1) or calibrating (-2) */
    int32_t busy;
    /* The virtual channels of that scan, and the one being converted */
    uint8_t scan_vch[ADC16H_MAX_SCAN];
    uint8_t scan_n;
    uint8_t scan_pos;

    /* The analog inputs and VREFH0, in microvolts */
    uint32_t an_uv[ADC16H_NR_AN];
    uint32_t vref_uv;
};

#endif /* HW_ADC_RENESAS_ADC16H_H */
