/*
 * Renesas general PWM timer (GPTW)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_TIMER_RENESAS_GPTW_H
#define HW_TIMER_RENESAS_GPTW_H

#include "hw/core/clock.h"
#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_RENESAS_GPTW "renesas-gptw"
OBJECT_DECLARE_SIMPLE_TYPE(RenesasGPTWState, RENESAS_GPTW)

#define GPTW_NR_CH      16
/* The outputs GTIOCnA and GTIOCnB: gpio out 2 * n (A) and 2 * n + 1 (B) */
#define GPTW_NR_OUT     (2 * GPTW_NR_CH)
/* The common registers, then channel n at 0x100 * (n + 1) */
#define GPTW_SIZE       (0x100 * (GPTW_NR_CH + 1))

typedef struct GPTWChannel {
    struct RenesasGPTWState *gpt;
    QEMUTimer timer;
    int n;

    uint32_t gtwp;
    uint32_t gtcr;
    uint32_t gtuddtyc;
    uint32_t gtior;
    uint32_t gtber;
    uint32_t gtccr[6];          /* GTCCRA, B, C, E, D, F (address order) */
    uint32_t gtpr;
    uint32_t gtpbr;
    /*
     * The counter has the value cnt after `ticks` counts since base_ns,
     * when the count clock last changed.
     */
    uint32_t cnt;
    int64_t base_ns;
    uint64_t ticks;
    /* GTUDDTYC.OxDTY in effect, taken on at a start or a cycle end */
    uint8_t forced[2];
    /* The levels of GTIOCnA and GTIOCnB */
    bool level[2];
} GPTWChannel;

struct RenesasGPTWState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    /* GTCLK: PCLKD, 0 Hz while the module is stopped */
    Clock *gtclk;
    qemu_irq out[GPTW_NR_OUT];

    uint32_t gtclkcr;
    GPTWChannel ch[GPTW_NR_CH];
};

#endif /* HW_TIMER_RENESAS_GPTW_H */
