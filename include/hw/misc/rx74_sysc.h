/*
 * RX74M / RX74N system controller: clocks, module stop, write protection
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RX74_SYSC_H
#define HW_MISC_RX74_SYSC_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX74_SYSC "rx74-sysc"
OBJECT_DECLARE_SIMPLE_TYPE(RX74SyscState, RX74_SYSC)

#define RX74_SYSC_SIZE  0x1000
#define RX74_NR_MSTPCR  6

/* The clocks of the modules that MSTPCRx stops, gated by their bits */
enum {
    RX74_MCLK_CMT0,     /* CMT unit 0 (CMT0, CMT1) */
    RX74_MCLK_CMT1,     /* CMT unit 1 (CMT2, CMT3) */
    RX74_MCLK_CMTW0,
    RX74_MCLK_CMTW1,
    RX74_MCLK_CAC,
    RX74_MCLK_GPTW,     /* GTCLK = PCLKD */
    RX74_MCLK_ADC,      /* ADCLK = ADCCLK */
    RX74_MCLK_DAC,
    RX74_MCLK_TEMPS,
    RX74_NR_MCLK
};

struct RX74SyscState {
    SysBusDevice parent_obj;

    MemoryRegion sysc;
    MemoryRegion mstp;
    MemoryRegion mram;
    MemoryRegion sram;

    uint8_t regs[RX74_SYSC_SIZE];
    uint32_t mstpcr[RX74_NR_MSTPCR];
    uint32_t mrcfreq;
    uint32_t mrefreq;
    uint16_t sramprcr;
    uint8_t sramwtsc;

    uint32_t main_hz;

    /* The oscillators and PLL1's output P (0 Hz while stopped) */
    Clock *mosc;
    Clock *moco;
    Clock *pll1p;
    /* The internal clocks */
    Clock *iclk;
    Clock *pclka;
    Clock *pclkb;
    Clock *pclkd;
    Clock *mclk[RX74_NR_MCLK];
};

#endif /* HW_MISC_RX74_SYSC_H */
