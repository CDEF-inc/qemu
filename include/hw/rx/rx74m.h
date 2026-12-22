/*
 * RX74M (R5K574MC) microcontroller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RX_RX74M_H
#define HW_RX_RX74M_H

#include "hw/adc/renesas_adc16h.h"
#include "hw/gpio/rx74_port.h"
#include "hw/intc/rx_icu.h"
#include "hw/misc/renesas_cac.h"
#include "hw/misc/rx74_sysc.h"
#include "hw/timer/renesas_cmt.h"
#include "hw/timer/renesas_cmtw.h"
#include "hw/timer/renesas_gptw.h"
#include "qom/object.h"
#include "target/rx/cpu.h"

#define TYPE_RX74M_MCU "rx74m-mcu"
OBJECT_DECLARE_SIMPLE_TYPE(RX74MState, RX74M_MCU)

#define RX74M_NR_CMT    2
#define RX74M_NR_CMTW   2
#define RX74M_NR_CAC    3

struct RX74MState {
    DeviceState parent_obj;

    RXCPU cpu;
    RXICUState icu;
    RX74SyscState sysc;
    RCMTState cmt[RX74M_NR_CMT];
    RenesasCMTWState cmtw[RX74M_NR_CMTW];
    RenesasCACState cac[RX74M_NR_CAC];
    RenesasGPTWState gptw;
    RX74PortState port;
    RenesasADC16HState adc;
    RenesasDAC12State dac;
    RX74TempsState temps;

    MemoryRegion lram;
    MemoryRegion lram_bus;
    MemoryRegion ram;
    MemoryRegion mram;
};

#endif /* HW_RX_RX74M_H */
