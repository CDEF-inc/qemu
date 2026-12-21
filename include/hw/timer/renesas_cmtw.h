/*
 * Renesas 32-bit compare match timer W (CMTW)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_RENESAS_CMTW_H
#define HW_TIMER_RENESAS_CMTW_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RENESAS_CMTW "renesas-cmtw"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasCMTWState, RENESAS_CMTW)

struct RenesasCMTWState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    Clock *pck;
    qemu_irq cmwi;
    QEMUTimer timer;

    bool running;
    uint16_t cmwcr;
    uint16_t cmwior;
    /*
     * The counter had the value cnt at the virtual time tick; since then
     * the first `matches` compare matches have been handled.
     */
    uint32_t cnt;
    int64_t tick;
    uint64_t matches;
    uint32_t cmwcor;
};

#endif /* HW_TIMER_RENESAS_CMTW_H */
