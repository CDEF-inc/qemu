/*
 * Renesas 12-bit D/A converter (DAC12), two channels
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RENESAS_DAC12_H
#define HW_MISC_RENESAS_DAC12_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RENESAS_DAC12 "renesas-dac12"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasDAC12State, RENESAS_DAC12)

#define DAC12_NR_CH     2
/* Channel n at 0x100 * n */
#define DAC12_SIZE      0x200

struct RenesasDAC12State {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    /* The bus clock, 0 Hz while the module is stopped */
    Clock *pclk;

    uint16_t dadr[DAC12_NR_CH];
    uint32_t dacr0[DAC12_NR_CH];
    uint32_t dacr1[DAC12_NR_CH];
    uint32_t dacr2[DAC12_NR_CH];
};

/*
 * The voltage that channel n gives the internal peripherals (the A/D
 * converter), in microvolts of a reference of vref_uv; 0 while the
 * channel or its internal output is off
 */
uint32_t renesas_dac12_internal_uv(RenesasDAC12State *s, int n,
                                   uint32_t vref_uv);

#endif /* HW_MISC_RENESAS_DAC12_H */
