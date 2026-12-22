/*
 * RX74M (R5K574MC) microcontroller and the EK-RX74M board
 *
 * Datasheet: RX74M Group User's Manual: Hardware (Rev.1.10 R01UH1055JJ0110);
 * EK-RX74M v1 User's Manual (R20UT5609EG0100)
 *
 * The RXv3e core in the root world and the peripherals at their secure
 * addresses (bit 31 set), as a reset leaves them. There is no memory
 * protection between the worlds and no non-secure view of the memory. The
 * peripherals without a model read as 0 (-d unimp shows the accesses). The
 * RX74N has the same registers at the same addresses but the EtherCAT slave
 * controller and the DSMIF, which are not modelled, so its programs run too.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "elf.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "hw/misc/unimp.h"
#include "hw/rx/rx74m.h"
#include "qobject/qlist.h"
#include "system/address-spaces.h"
#include "system/reset.h"

#define RX74M_LRAM_BASE     0x80000000
#define RX74M_LRAM_BUS_BASE 0x82800000  /* the LRAM for the other masters */
#define RX74M_LRAM_SIZE     (256 * KiB)
#define RX74M_RAM_BASE      0x82000000
#define RX74M_RAM_SIZE      (1536 * KiB)
#define RX74M_MRAM_BASE     0xfff00000
#define RX74M_MRAM_SIZE     (1 * MiB)

#define RX74M_RESET_VECTOR  0xfffffffc

#define RX74M_IO0_BASE      0x87000000
#define RX74M_IO0_SIZE      (1 * MiB)
#define RX74M_IO1_BASE      0x87400000
#define RX74M_IO1_SIZE      (12 * MiB)

#define RX74M_ICU_BASE      0x87006000
#define RX74M_SYSC_BASE     0x87019000
#define RX74M_SRAMC_BASE    0x8701c000
#define RX74M_MRCFREQ_BASE  0x8709c004
#define RX74M_CAC_BASE      0x87802400
#define RX74M_CAC_STRIDE    0x80
#define RX74M_MSTP_BASE     0x87803000
#define RX74M_CMT_BASE      0x87826000
#define RX74M_CMT_STRIDE    0x10
#define RX74M_CMTW_BASE     0x87826100
#define RX74M_CMTW_STRIDE   0x40

#define RX74M_ADC_BASE      0x87438000
#define RX74M_DAC_BASE      0x87833000
#define RX74M_TEMPS_BASE    0x87835000
#define RX74M_TSCDR_BASE    0x86c12da0
#define RX74M_GPTW_BASE     0x8742bf00
#define RX74M_PORT_BASE     0x87c00000

#define RX74M_CMI0_IRQ      28
#define RX74M_CMWI0_IRQ     30

/*
 * The IPR register of a vector: up to 31 the ones below, and IPRn for vector
 * n from 32 (manual table 15.5; vectors 21 to 25 are reserved).
 */
static uint8_t rx74m_ipr(int vector)
{
    static const uint8_t low[] = {
        [16] = 0, [17] = 1, [18] = 2, [19] = 19, [20] = 20,
        [21] = 21, [22] = 22, [23] = 23, [24] = 24, [25] = 25,
        [26] = 8, [27] = 3, [28] = 4, [29] = 5, [30] = 6, [31] = 7,
    };

    return vector < ARRAY_SIZE(low) ? low[vector] : vector;
}

/* Level-detected vectors (the IRQ pins are selectable by IRQCR) */
static const uint8_t rx74m_level_irqs[] = {
    16, 17, 18, 19, 20,
    64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79,
    80, 81, 82, 83, 84, 90, 94,
    102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115,
    116, 117, 118, 119, 124,
};

/*
 * The peripheral outputs that reach the pins: entries of the port's
 * "func-map" (pin, PSEL), with the GPTW output (2 * channel + 0 for
 * GTIOCnA, 1 for GTIOCnB) that drives them
 */
static const struct {
    uint8_t port, bit, psel, gptw_out;
} rx74m_gptw_pins[] = {
    { 0x0f, 5, 3, 2 * 8 + 1 },  /* PF05: GTIOC8B (LED1 on the EK-RX74M) */
    { 0x08, 7, 3, 2 * 14 + 1 }, /* P807: GTIOC14B (LED2) */
};

static bool rx74m_realize_port(RX74MState *s, Error **errp)
{
    DeviceState *port = DEVICE(&s->port);
    QList *map = qlist_new();
    int i;

    for (i = 0; i < ARRAY_SIZE(rx74m_gptw_pins); i++) {
        qlist_append_int(map, RX74_FUNC(RX74_PIN(rx74m_gptw_pins[i].port,
                                                 rx74m_gptw_pins[i].bit),
                                        rx74m_gptw_pins[i].psel));
    }
    qdev_prop_set_array(port, "func-map", map);
    if (!sysbus_realize(SYS_BUS_DEVICE(port), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(port), 0, RX74M_PORT_BASE);

    qdev_connect_clock_in(DEVICE(&s->gptw), "gtclk",
                          qdev_get_clock_out(DEVICE(&s->sysc),
                                             "gptw-gtclk"));
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->gptw), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gptw), 0, RX74M_GPTW_BASE);
    for (i = 0; i < ARRAY_SIZE(rx74m_gptw_pins); i++) {
        qdev_connect_gpio_out(DEVICE(&s->gptw), rx74m_gptw_pins[i].gptw_out,
                              qdev_get_gpio_in_named(port, "func", i));
    }
    return true;
}

/* The A/D converter with the D/A converter and temperature sensor */
static bool rx74m_realize_analog(RX74MState *s, Error **errp)
{
    DeviceState *sysc = DEVICE(&s->sysc);

    qdev_connect_clock_in(DEVICE(&s->dac), "pclk",
                          qdev_get_clock_out(sysc, "dac-pck"));
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dac), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->dac), 0, RX74M_DAC_BASE);

    qdev_connect_clock_in(DEVICE(&s->temps), "pclk",
                          qdev_get_clock_out(sysc, "temps-pck"));
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->temps), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->temps), 0, RX74M_TEMPS_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->temps), 1, RX74M_TSCDR_BASE);

    qdev_connect_clock_in(DEVICE(&s->adc), "adclk",
                          qdev_get_clock_out(sysc, "adc-adclk"));
    object_property_set_link(OBJECT(&s->adc), "dac", OBJECT(&s->dac),
                             &error_abort);
    object_property_set_link(OBJECT(&s->adc), "temps", OBJECT(&s->temps),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->adc), errp)) {
        return false;
    }
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->adc), 0, RX74M_ADC_BASE);
    return true;
}

static bool rx74m_realize_icu(RX74MState *s, Error **errp)
{
    DeviceState *icu = DEVICE(&s->icu);
    SysBusDevice *sbd = SYS_BUS_DEVICE(icu);
    QList *ipr_map = qlist_new();
    QList *trigger_level = qlist_new();
    int i;

    for (i = 0; i < NR_IRQS; i++) {
        qlist_append_int(ipr_map, rx74m_ipr(i));
    }
    qdev_prop_set_array(icu, "ipr-map", ipr_map);
    for (i = 0; i < ARRAY_SIZE(rx74m_level_irqs); i++) {
        qlist_append_int(trigger_level, rx74m_level_irqs[i]);
    }
    qdev_prop_set_array(icu, "trigger-level", trigger_level);
    qdev_prop_set_bit(icu, "swint2", true);
    if (!sysbus_realize(sbd, errp)) {
        return false;
    }
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_IRQ));
    sysbus_connect_irq(sbd, 1, qdev_get_gpio_in(DEVICE(&s->cpu), RX_CPU_FIR));
    sysbus_connect_irq(sbd, 2, qdev_get_gpio_in(icu, SWI));
    sysbus_mmio_map(sbd, 0, RX74M_ICU_BASE);
    s->cpu.env.ack = qdev_get_gpio_in_named(icu, "ack", 0);
    return true;
}

static void rx74m_mcu_realize(DeviceState *dev, Error **errp)
{
    static const char * const cmt_clk[] = { "cmt0-pck", "cmt1-pck" };
    static const char * const cmtw_clk[] = { "cmtw0-pck", "cmtw1-pck" };
    RX74MState *s = RX74M_MCU(dev);
    DeviceState *sysc = DEVICE(&s->sysc);
    MemoryRegion *sysmem = get_system_memory();
    SysBusDevice *sbd;
    int i;

    if (!memory_region_init_ram(&s->lram, OBJECT(dev), "rx74m.lram",
                                RX74M_LRAM_SIZE, errp) ||
        !memory_region_init_ram(&s->ram, OBJECT(dev), "rx74m.ram",
                                RX74M_RAM_SIZE, errp) ||
        !memory_region_init_rom(&s->mram, OBJECT(dev), "rx74m.mram",
                                RX74M_MRAM_SIZE, errp)) {
        return;
    }
    memory_region_init_alias(&s->lram_bus, OBJECT(dev), "rx74m.lram-bus",
                             &s->lram, 0, RX74M_LRAM_SIZE);
    memory_region_add_subregion(sysmem, RX74M_LRAM_BASE, &s->lram);
    memory_region_add_subregion(sysmem, RX74M_LRAM_BUS_BASE, &s->lram_bus);
    memory_region_add_subregion(sysmem, RX74M_RAM_BASE, &s->ram);
    memory_region_add_subregion(sysmem, RX74M_MRAM_BASE, &s->mram);
    create_unimplemented_device("rx74m.io0", RX74M_IO0_BASE, RX74M_IO0_SIZE);
    create_unimplemented_device("rx74m.io1", RX74M_IO1_BASE, RX74M_IO1_SIZE);

    if (!qdev_realize(DEVICE(&s->cpu), NULL, errp) ||
        !rx74m_realize_icu(s, errp)) {
        return;
    }

    sbd = SYS_BUS_DEVICE(sysc);
    if (!sysbus_realize(sbd, errp)) {
        return;
    }
    sysbus_mmio_map(sbd, 0, RX74M_SYSC_BASE);
    sysbus_mmio_map(sbd, 1, RX74M_MSTP_BASE);
    sysbus_mmio_map(sbd, 2, RX74M_MRCFREQ_BASE);
    sysbus_mmio_map(sbd, 3, RX74M_SRAMC_BASE);

    for (i = 0; i < RX74M_NR_CMT; i++) {
        sbd = SYS_BUS_DEVICE(&s->cmt[i]);
        qdev_connect_clock_in(DEVICE(sbd), "pck",
                              qdev_get_clock_out(sysc, cmt_clk[i]));
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, RX74M_CMT_BASE + i * RX74M_CMT_STRIDE);
    }
    /* CMI2 and CMI3 need the selectable interrupts, which are not there. */
    for (i = 0; i < CMT_NR_IRQ; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->cmt[0]), i,
                           qdev_get_gpio_in(DEVICE(&s->icu),
                                            RX74M_CMI0_IRQ + i));
    }

    for (i = 0; i < RX74M_NR_CMTW; i++) {
        sbd = SYS_BUS_DEVICE(&s->cmtw[i]);
        qdev_connect_clock_in(DEVICE(sbd), "pck",
                              qdev_get_clock_out(sysc, cmtw_clk[i]));
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        sysbus_mmio_map(sbd, 0, RX74M_CMTW_BASE + i * RX74M_CMTW_STRIDE);
        sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->icu),
                                                    RX74M_CMWI0_IRQ + i));
    }

    for (i = 0; i < RX74M_NR_CAC; i++) {
        DeviceState *cac = DEVICE(&s->cac[i]);

        qdev_connect_clock_in(cac, "pck", qdev_get_clock_out(sysc, "cac-pck"));
        qdev_connect_clock_in(cac, "mosc", qdev_get_clock_out(sysc, "mosc"));
        qdev_connect_clock_in(cac, "moco", qdev_get_clock_out(sysc, "moco"));
        /* CAC2's PLL clock is PLL2's output P: no PLL2 here. */
        if (i == 1) {
            qdev_connect_clock_in(cac, "pll",
                                  qdev_get_clock_out(sysc, "pll1p"));
        }
        if (!sysbus_realize(SYS_BUS_DEVICE(cac), errp)) {
            return;
        }
        sysbus_mmio_map(SYS_BUS_DEVICE(cac), 0,
                        RX74M_CAC_BASE + i * RX74M_CAC_STRIDE);
    }

    if (rx74m_realize_port(s, errp)) {
        rx74m_realize_analog(s, errp);
    }
}

static void rx74m_mcu_init(Object *obj)
{
    RX74MState *s = RX74M_MCU(obj);
    int i;

    object_initialize_child(obj, "cpu", &s->cpu, TYPE_RXV3E_CPU);
    object_initialize_child(obj, "icu", &s->icu, TYPE_RX_ICU);
    object_initialize_child(obj, "sysc", &s->sysc, TYPE_RX74_SYSC);
    object_property_add_alias(obj, "main-frequency-hz", OBJECT(&s->sysc),
                              "main-frequency-hz");
    for (i = 0; i < RX74M_NR_CMT; i++) {
        object_initialize_child(obj, "cmt[*]", &s->cmt[i], TYPE_RENESAS_CMT);
    }
    for (i = 0; i < RX74M_NR_CMTW; i++) {
        object_initialize_child(obj, "cmtw[*]", &s->cmtw[i],
                                TYPE_RENESAS_CMTW);
    }
    for (i = 0; i < RX74M_NR_CAC; i++) {
        object_initialize_child(obj, "cac[*]", &s->cac[i], TYPE_RENESAS_CAC);
    }
    object_initialize_child(obj, "gptw", &s->gptw, TYPE_RENESAS_GPTW);
    object_initialize_child(obj, "port", &s->port, TYPE_RX74_PORT);
    object_initialize_child(obj, "adc", &s->adc, TYPE_RENESAS_ADC16H);
    object_initialize_child(obj, "dac", &s->dac, TYPE_RENESAS_DAC12);
    object_initialize_child(obj, "temps", &s->temps, TYPE_RX74_TEMPS);
}

static void rx74m_mcu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = rx74m_mcu_realize;
    dc->desc = "RX74M (R5K574MC)";
    /* Maps itself into the system memory and has the CPU. */
    dc->user_creatable = false;
}

#define TYPE_EK_RX74M_MACHINE MACHINE_TYPE_NAME("ek-rx74m")
OBJECT_DECLARE_SIMPLE_TYPE(EKRX74MState, EK_RX74M_MACHINE)

struct EKRX74MState {
    MachineState parent_obj;

    RX74MState mcu;
    /* Where a program without a reset vector (in RAM) starts */
    uint32_t entry;
    bool has_vector;
};

static void ek_rx74m_reset(MachineState *machine, ResetType type)
{
    EKRX74MState *s = EK_RX74M_MACHINE(machine);
    uint32_t pc = s->entry;

    qemu_devices_reset(type);
    /* The CPU's own reset only finds the vector the first time. */
    if (s->has_vector) {
        pc = address_space_ldl_le(&address_space_memory, RX74M_RESET_VECTOR,
                                  MEMTXATTRS_UNSPECIFIED, NULL);
    }
    cpu_set_pc(CPU(&s->mcu.cpu), pc);
}

static void ek_rx74m_init(MachineState *machine)
{
    EKRX74MState *s = EK_RX74M_MACHINE(machine);

    object_initialize_child(OBJECT(machine), "mcu", &s->mcu, TYPE_RX74M_MCU);
    /* X1, the 24 MHz crystal */
    qdev_prop_set_uint32(DEVICE(&s->mcu), "main-frequency-hz", 24000000);
    qdev_realize(DEVICE(&s->mcu), NULL, &error_fatal);

    if (machine->firmware &&
        rom_add_file_fixed(machine->firmware, RX74M_MRAM_BASE, 0) < 0) {
        error_report("could not load the code MRAM image '%s'",
                     machine->firmware);
        exit(1);
    }
    if (machine->kernel_filename) {
        uint64_t entry;

        /*
         * An ELF file. It starts from its reset vector if it has one, or
         * else (a program in RAM) from its entry point.
         */
        if (load_elf(machine->kernel_filename, NULL, NULL, NULL, &entry, NULL,
                     NULL, NULL, ELFDATA2LSB, EM_RX, 0, 0) < 0) {
            error_report("could not load the ELF file '%s'",
                         machine->kernel_filename);
            exit(1);
        }
        s->entry = entry;
    }
    s->has_vector = rom_ptr(RX74M_RESET_VECTOR, 4) != NULL;
}

static void ek_rx74m_class_init(ObjectClass *oc, const void *data)
{
    static const char * const valid_cpu_types[] = { TYPE_RXV3E_CPU, NULL };
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Renesas EK-RX74M (R5K574MC, RXv3e)";
    mc->init = ek_rx74m_init;
    mc->reset = ek_rx74m_reset;
    mc->default_cpu_type = TYPE_RXV3E_CPU;
    mc->valid_cpu_types = valid_cpu_types;
}

static const TypeInfo rx74m_types[] = {
    {
        .name = TYPE_RX74M_MCU,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(RX74MState),
        .instance_init = rx74m_mcu_init,
        .class_init = rx74m_mcu_class_init,
    }, {
        .name = TYPE_EK_RX74M_MACHINE,
        .parent = TYPE_MACHINE,
        .instance_size = sizeof(EKRX74MState),
        .class_init = ek_rx74m_class_init,
    }
};

DEFINE_TYPES(rx74m_types)
