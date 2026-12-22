/*
 * RX74M / RX74N I/O ports and pin function selection (PFS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_RX74_PORT_H
#define HW_GPIO_RX74_PORT_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RX74_PORT "rx74-port"
OBJECT_DECLARE_SIMPLE_TYPE(RX74PortState, RX74_PORT)

/* Ports 0 to 9 and A to G (0x0A to 0x10), 16 pins each */
#define RX74_NR_PORTS   17
#define RX74_NR_PINS    (16 * RX74_NR_PORTS)
#define RX74_PIN(port, bit)     ((port) * 16 + (bit))
#define RX74_PORT_SIZE  0xe00

/*
 * The peripheral outputs a pin can take, "func-map" entries of
 * RX74_FUNC(pin, psel): input line i of "func" is the output of entry i.
 */
#define RX74_FUNC(pin, psel)    ((pin) << 8 | (psel))
#define RX74_MAX_FUNCS  32

struct RX74PortState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    /* The pin levels out ("pin", for what is on the board) */
    qemu_irq pin_out[RX74_NR_PINS];

    uint32_t pfs[RX74_NR_PINS];
    uint8_t pwpr;
    /* Levels from outside ("pin-in"); a pin without one floats. */
    bool ext_set[RX74_NR_PINS];
    bool ext_level[RX74_NR_PINS];
    bool func_level[RX74_MAX_FUNCS];
    /* The levels last sent on pin_out */
    bool level[RX74_NR_PINS];

    uint32_t nr_funcs;
    uint32_t *funcs;
};

#endif /* HW_GPIO_RX74_PORT_H */
