/*
 * RX74M / RX74N I/O ports and pin function selection (PFS)
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110),
 * section 22
 *
 * PmnPFS of every pin with its write protection (PWPR_S), and the data
 * registers of each port: PDR / PODR (PCNTR1), PIDR (PCNTR2) and POSR /
 * PORR (PCNTR3). PDR and PODR are the bits of the same names in PmnPFS.
 *
 * The level of a pin: with PMR = 1, the output of the peripheral that PSEL
 * selects, as far as the board connects it ("func" inputs and "func-map");
 * with PDR = 1, PODR; else the level from outside ("pin-in"), or high with
 * the pull-up (PCR) and low without. Analog pins (ASEL) read as low. The
 * levels go out on "pin". Not modelled: the port groups, the drive
 * capacity, open drain and the non-secure registers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "hw/gpio/rx74_port.h"
#include "migration/vmstate.h"

/* Offsets from 0x87C00000 */
#define A_PORT_END      (0x20 * RX74_NR_PORTS)
REG32(PCNTR1, 0x00)     /* PDR, PODR at + 2 */
REG32(PCNTR2, 0x04)     /* PIDR, EIDR at + 2 */
REG32(PCNTR3, 0x08)     /* POSR, PORR at + 2 */
#define PFS_BASE           0x800
REG32(PFS, 0)
    FIELD(PFS, PODR, 0, 1)
    FIELD(PFS, PIDR, 1, 1)
    FIELD(PFS, PDR, 2, 1)
    FIELD(PFS, PCR, 4, 1)
    FIELD(PFS, ASEL, 15, 1)
    FIELD(PFS, PMR, 16, 1)
    FIELD(PFS, PSEL, 24, 7)
#define PFS_WRITABLE    0x7f01ff55
REG8(PWPR_S, 0xd14)
    FIELD(PWPR_S, PFSWE, 6, 1)
    FIELD(PWPR_S, B0WI, 7, 1)

static bool port_level(RX74PortState *s, int pin)
{
    uint32_t pfs = s->pfs[pin];

    if (pfs & R_PFS_PMR_MASK) {
        for (int i = 0; i < s->nr_funcs; i++) {
            if (s->funcs[i] == RX74_FUNC(pin, FIELD_EX32(pfs, PFS, PSEL))) {
                return s->func_level[i];
            }
        }
        return false;
    }
    if (pfs & R_PFS_PDR_MASK) {
        return pfs & R_PFS_PODR_MASK;
    }
    if (pfs & R_PFS_ASEL_MASK) {
        return false;
    }
    return s->ext_set[pin] ? s->ext_level[pin] : !!(pfs & R_PFS_PCR_MASK);
}

static void port_update(RX74PortState *s, int pin)
{
    bool level = port_level(s, pin);

    if (level != s->level[pin]) {
        s->level[pin] = level;
        qemu_set_irq(s->pin_out[pin], level);
    }
}

/* Sets the PmnPFS bits in `mask` of the 16 pins of `port` from `bits`. */
static void port_set_bits(RX74PortState *s, int port, uint32_t mask,
                          uint16_t bits, uint16_t which)
{
    for (int b = 0; b < 16; b++) {
        int pin = RX74_PIN(port, b);

        if (which & (1 << b)) {
            s->pfs[pin] = (s->pfs[pin] & ~mask) | (bits & (1 << b) ? mask : 0);
            port_update(s, pin);
        }
    }
}

static uint16_t port_get_bits(RX74PortState *s, int port, uint32_t mask)
{
    uint16_t v = 0;

    for (int b = 0; b < 16; b++) {
        if (s->pfs[RX74_PIN(port, b)] & mask) {
            v |= 1 << b;
        }
    }
    return v;
}

/* The 32-bit word at `addr` (aligned) */
static uint32_t port_read_word(RX74PortState *s, hwaddr addr)
{
    if (addr < A_PORT_END) {
        int port = addr / 0x20;

        switch (addr & 0x1f) {
        case A_PCNTR1:
            return port_get_bits(s, port, R_PFS_PDR_MASK) |
                   port_get_bits(s, port, R_PFS_PODR_MASK) << 16;
        case A_PCNTR2: {
            uint32_t v = 0;

            for (int b = 0; b < 16; b++) {
                v |= port_level(s, RX74_PIN(port, b)) << b;
            }
            return v;
        }
        case A_PCNTR3:
            return 0;
        }
    } else if (addr >= PFS_BASE && addr < PFS_BASE + 4 * RX74_NR_PINS) {
        int pin = (addr - PFS_BASE) / 4;

        return FIELD_DP32(s->pfs[pin], PFS, PIDR, port_level(s, pin));
    } else if (addr == (A_PWPR_S & ~3)) {
        return s->pwpr << 8 * (A_PWPR_S & 3);
    }
    qemu_log_mask(LOG_UNIMP, "rx74_port: read at 0x%" HWADDR_PRIX
                  " not implemented\n", addr);
    return 0;
}

/* Writes the bytes of `val` in `mask` to the word at `addr` (aligned). */
static void port_write_word(RX74PortState *s, hwaddr addr, uint32_t val,
                            uint32_t mask)
{
    if (addr < A_PORT_END) {
        int port = addr / 0x20;

        switch (addr & 0x1f) {
        case A_PCNTR1:
            port_set_bits(s, port, R_PFS_PDR_MASK, val, mask);
            port_set_bits(s, port, R_PFS_PODR_MASK, val >> 16, mask >> 16);
            return;
        case A_PCNTR2:
            return;
        case A_PCNTR3:
            /* POSR sets PODR bits, PORR clears them. */
            port_set_bits(s, port, R_PFS_PODR_MASK, 0xffff, val & mask);
            port_set_bits(s, port, R_PFS_PODR_MASK, 0, (val & mask) >> 16);
            return;
        }
    } else if (addr >= PFS_BASE && addr < PFS_BASE + 4 * RX74_NR_PINS) {
        int pin = (addr - PFS_BASE) / 4;

        if (!(s->pwpr & R_PWPR_S_PFSWE_MASK)) {
            qemu_log_mask(LOG_GUEST_ERROR, "rx74_port: write to PmnPFS "
                          "while PWPR_S protects it\n");
            return;
        }
        mask &= PFS_WRITABLE;
        s->pfs[pin] = (s->pfs[pin] & ~mask) | (val & mask);
        port_update(s, pin);
        return;
    } else if (addr == (A_PWPR_S & ~3)) {
        uint8_t v = val >> 8 * (A_PWPR_S & 3);

        if (!(mask >> 8 * (A_PWPR_S & 3) & 0xff)) {
            return;
        }
        /* PFSWE changes only while B0WI is 0. */
        if (s->pwpr & R_PWPR_S_B0WI_MASK) {
            v = (v & ~R_PWPR_S_PFSWE_MASK) | (s->pwpr & R_PWPR_S_PFSWE_MASK);
        }
        s->pwpr = v & (R_PWPR_S_B0WI_MASK | R_PWPR_S_PFSWE_MASK);
        return;
    }
    qemu_log_mask(LOG_UNIMP, "rx74_port: write at 0x%" HWADDR_PRIX
                  " not implemented\n", addr);
}

static uint64_t port_read(void *opaque, hwaddr addr, unsigned size)
{
    unsigned shift = 8 * (addr & 3);

    return extract64(port_read_word(opaque, addr & ~3), shift, 8 * size);
}

static void port_write(void *opaque, hwaddr addr, uint64_t val,
                       unsigned size)
{
    unsigned shift = 8 * (addr & 3);

    port_write_word(opaque, addr & ~3, val << shift,
                    MAKE_64BIT_MASK(shift, 8 * size));
}

static const MemoryRegionOps port_ops = {
    .read = port_read,
    .write = port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void port_func_in(void *opaque, int n, int level)
{
    RX74PortState *s = opaque;

    s->func_level[n] = level;
    port_update(s, s->funcs[n] >> 8);
}

static void port_pin_in(void *opaque, int pin, int level)
{
    RX74PortState *s = opaque;

    s->ext_set[pin] = true;
    s->ext_level[pin] = level;
    port_update(s, pin);
}

static void port_reset_hold(Object *obj, ResetType type)
{
    RX74PortState *s = RX74_PORT(obj);

    memset(s->pfs, 0, sizeof(s->pfs));
    s->pwpr = R_PWPR_S_B0WI_MASK;
    for (int pin = 0; pin < RX74_NR_PINS; pin++) {
        port_update(s, pin);
    }
}

static void port_realize(DeviceState *dev, Error **errp)
{
    RX74PortState *s = RX74_PORT(dev);

    if (s->nr_funcs > RX74_MAX_FUNCS) {
        error_setg(errp, "rx74-port: at most %d func-map entries",
                   RX74_MAX_FUNCS);
        return;
    }
    for (int i = 0; i < s->nr_funcs; i++) {
        if (s->funcs[i] >> 8 >= RX74_NR_PINS) {
            error_setg(errp, "rx74-port: func-map entry %d: no pin %u", i,
                       s->funcs[i] >> 8);
            return;
        }
    }
    qdev_init_gpio_in_named(dev, port_func_in, "func", s->nr_funcs);
}

static void port_init(Object *obj)
{
    RX74PortState *s = RX74_PORT(obj);

    memory_region_init_io(&s->iomem, obj, &port_ops, s, TYPE_RX74_PORT,
                          RX74_PORT_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), s->pin_out, "pin", RX74_NR_PINS);
    qdev_init_gpio_in_named(DEVICE(obj), port_pin_in, "pin-in",
                            RX74_NR_PINS);
}

static const VMStateDescription vmstate_port = {
    .name = TYPE_RX74_PORT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(pfs, RX74PortState, RX74_NR_PINS),
        VMSTATE_UINT8(pwpr, RX74PortState),
        VMSTATE_BOOL_ARRAY(ext_set, RX74PortState, RX74_NR_PINS),
        VMSTATE_BOOL_ARRAY(ext_level, RX74PortState, RX74_NR_PINS),
        VMSTATE_BOOL_ARRAY(func_level, RX74PortState, RX74_MAX_FUNCS),
        VMSTATE_BOOL_ARRAY(level, RX74PortState, RX74_NR_PINS),
        VMSTATE_END_OF_LIST()
    }
};

static const Property port_properties[] = {
    DEFINE_PROP_ARRAY("func-map", RX74PortState, nr_funcs, funcs,
                      qdev_prop_uint32, uint32_t),
};

static void port_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = port_realize;
    dc->vmsd = &vmstate_port;
    dc->desc = "RX74 I/O ports and pin function selection";
    rc->phases.hold = port_reset_hold;
    device_class_set_props(dc, port_properties);
}

static const TypeInfo port_types[] = {
    {
        .name = TYPE_RX74_PORT,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RX74PortState),
        .instance_init = port_init,
        .class_init = port_class_init,
    }
};

DEFINE_TYPES(port_types)
