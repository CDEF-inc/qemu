/*
 * Renesas clock frequency accuracy measurement circuit (CAC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RENESAS_CAC_H
#define HW_MISC_RENESAS_CAC_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RENESAS_CAC "renesas-cac"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasCACState, RENESAS_CAC)

struct RenesasCACState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QEMUTimer timer;
    /* PCLKB, stopped with the module, and the clocks to measure */
    Clock *pck;
    Clock *mosc;
    Clock *moco;
    Clock *pll;         /* PLL output P, which is measured divided by 16 */

    uint8_t cacr0;
    uint8_t cacr1;
    uint8_t cacr2;
    uint8_t caicr;
    uint8_t castr;
    uint16_t caulvr;
    uint16_t callvr;
    uint16_t cacntbr;
    /* The first edge of the reference has come */
    bool started;
};

#endif /* HW_MISC_RENESAS_CAC_H */
