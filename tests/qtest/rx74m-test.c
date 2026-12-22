/*
 * QTest testcases for the RX74M's clocks, module stop, timers and ICU
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "qobject/qdict.h"

#define ICU_IR(n)   (0x87006000 + (n))
#define ICU_IER(n)  (0x87006200 + (n) / 8)
#define ICU_IPR(n)  (0x87006300 + (n))
#define ICU_SWINTR  0x870062e0
#define ICU_SWINT2R 0x870062e1
#define SCKDIVCR    0x87019020
#define SCKSCR      0x87019026
#define PLLCR       0x8701902a
#define MOSCCR      0x87019032
#define OSCSF       0x8701903c
#define PLLCCR2     0x8701904c
#define PRCR_S      0x870193fa
#define MSTPCRC     0x87803008
#define CAC0        0x87802400
#define CAC1        0x87802480
#define MSTPCRF     0x87803014
#define CMSTR0      0x87826000
#define CMCR0       0x87826002
#define CMCNT0      0x87826004
#define CMCOR0      0x87826006
#define CMWSTR0     0x87826100
#define CMWCR0      0x87826104
#define CMWIOR0     0x87826108
#define CMWCNT0     0x87826110
#define CMWCOR0     0x87826114

#define MSTPCRE     0x87803010
#define PORTF       (0x87c00000 + 0x20 * 0xf)
#define PF05PFS     (0x87c00800 + 0x40 * 0xf + 4 * 5)
#define PF06PFS     (PF05PFS + 4)
#define PWPR_S      0x87c00d14
#define GTCLKCR     0x8742bf10
#define GPTW8       0x8742c800
#define GPTW14      0x8742ce00
#define PORT8       (0x87c00000 + 0x20 * 8)
#define P807PFS     (0x87c00800 + 0x40 * 8 + 4 * 7)

#define MSTPCRD     0x8780300c
#define ADCCKCR     0x8701905b
#define ADC         0x87438000
#define ADDR0       (ADC + 0x2000)
#define ADEXDR0     (ADC + 0x2180)
#define DAC0        0x87833000
#define TSCR        0x87835000
#define TSCDR       0x86c12da0
/* ADDOPCRCn: 12 bits unsigned */
#define FMT12U      (1 << 20 | 2 << 16)

#define CMI0        28
#define CMWI0       30

static void module_start(int bit)
{
    writel(MSTPCRF, readl(MSTPCRF) & ~(1u << bit));
}

/* PLL1 at 24 MHz x 40 / 2 = 480 MHz as the system clock, PCLKB = / 8 */
static void clock_480mhz(void)
{
    writew(PRCR_S, 0xa501);
    writeb(MOSCCR, 0);
    writew(PLLCCR2, 0x0551);
    writeb(PLLCR, 0);
    g_assert_cmphex(readb(OSCSF), ==, 0x28);
    writel(SCKDIVCR, 0x21122332);
    writeb(SCKSCR, 5);
    writew(PRCR_S, 0xa500);
}

static void test_protection(void)
{
    qtest_system_reset(global_qtest);
    g_assert_cmphex(readb(SCKSCR), ==, 1);
    g_assert_cmphex(readb(OSCSF), ==, 0);
    /* PRC0 is 0; a write of PRCR_S needs the key. */
    writeb(MOSCCR, 0);
    g_assert_cmphex(readb(MOSCCR), ==, 1);
    writew(PRCR_S, 0x0001);
    writeb(MOSCCR, 0);
    g_assert_cmphex(readb(MOSCCR), ==, 1);
    writew(PRCR_S, 0xa501);
    g_assert_cmphex(readw(PRCR_S), ==, 1);
    writeb(MOSCCR, 0);
    g_assert_cmphex(readb(MOSCCR), ==, 0);
    g_assert_cmphex(readb(OSCSF), ==, 0x08);
}

static void test_cmt_clock(void)
{
    uint16_t cnt;

    qtest_system_reset(global_qtest);
    /* Stopped after a reset: no access */
    writew(CMCOR0, 99);
    g_assert_cmphex(readw(CMCOR0), ==, 0);
    module_start(15);
    g_assert_cmphex(readw(CMCOR0), ==, 0xffff);

    /* The MOCO, 8 MHz / 8 */
    writew(CMSTR0, 1);
    clock_step(1000 * 1000);
    g_assert_cmpuint(readw(CMCNT0), ==, 1000);

    /* PCLKB 60 MHz / 8: the counter goes on at the new rate. */
    clock_480mhz();
    clock_step(1000 * 1000);
    g_assert_cmpuint(readw(CMCNT0), ==, 8500);

    /* It holds its value while the module is stopped. */
    writel(MSTPCRF, 0xffffffff);
    clock_step(1000 * 1000);
    module_start(15);
    cnt = readw(CMCNT0);
    g_assert_cmpuint(cnt, ==, 8500);
}

static void test_cmt_irq(void)
{
    qtest_system_reset(global_qtest);
    module_start(15);
    writew(CMCOR0, 999);
    writew(CMCR0, 1 << 6);
    writew(CMSTR0, 1);
    clock_step(999 * 1000);
    g_assert_cmphex(readb(ICU_IR(CMI0)), ==, 0);
    clock_step(1000);
    g_assert_cmphex(readb(ICU_IR(CMI0)), ==, 1);
    writeb(ICU_IR(CMI0), 0);
    g_assert_cmphex(readb(ICU_IR(CMI0)), ==, 0);
}

static void test_cmtw(void)
{
    qtest_system_reset(global_qtest);
    module_start(13);
    writew(CMWCR0, 1 << 3);
    writel(CMWCOR0, 999);
    writew(CMWSTR0, 1);

    /* Without CMWE there is no compare match and no clearing. */
    clock_step(1500 * 1000);
    g_assert_cmpuint(readl(CMWCNT0), ==, 1500);
    g_assert_cmphex(readb(ICU_IR(CMWI0)), ==, 0);

    writew(CMWSTR0, 0);
    writew(CMWIOR0, 1 << 15);
    writel(CMWCNT0, 0);
    writew(CMWSTR0, 1);
    clock_step(999 * 1000);
    g_assert_cmpuint(readl(CMWCNT0), ==, 999);
    g_assert_cmphex(readb(ICU_IR(CMWI0)), ==, 0);
    clock_step(1000);
    g_assert_cmpuint(readl(CMWCNT0), ==, 0);
    g_assert_cmphex(readb(ICU_IR(CMWI0)), ==, 1);

    /* The wrap of the 32-bit counter */
    writeb(ICU_IR(CMWI0), 0);
    writew(CMWSTR0, 0);
    writel(CMWCOR0, UINT32_MAX);
    writel(CMWCNT0, UINT32_MAX - 9);
    writew(CMWSTR0, 1);
    clock_step(9 * 1000);
    g_assert_cmphex(readl(CMWCNT0), ==, UINT32_MAX);
    g_assert_cmphex(readb(ICU_IR(CMWI0)), ==, 0);
    clock_step(3 * 1000);
    g_assert_cmpuint(readl(CMWCNT0), ==, 2);
    g_assert_cmphex(readb(ICU_IR(CMWI0)), ==, 1);
}

/* CACR0 to CACR2, the limits, then start; the flags after `ns` */
static uint8_t cac_measure(uint32_t cac, uint8_t cacr1, uint8_t cacr2,
                           uint16_t count, int64_t ns)
{
    writeb(cac + 1, cacr1);
    writeb(cac + 2, cacr2);
    writew(cac + 6, count);
    writew(cac + 8, count);
    writeb(cac, 1);
    clock_step(ns);
    return readb(cac + 4);
}

static void test_cac(void)
{
    qtest_system_reset(global_qtest);
    writel(MSTPCRC, readl(MSTPCRC) & ~1u);

    /*
     * PCLKB 60 MHz against PLL1P / 16 = 30 MHz, 32 cycles: exactly 64,
     * although the 1.0667 us period has no whole number of ns
     */
    clock_480mhz();
    g_assert_cmphex(cac_measure(CAC1, 5 << 1, 1 << 1 | 1, 64, 3000), ==, 2);
    g_assert_cmpuint(readw(CAC1 + 0xa), ==, 64);
    writeb(CAC1, 0);

    /* A reference that starts later: the main clock, stopped after reset */
    qtest_system_reset(global_qtest);
    writel(MSTPCRC, readl(MSTPCRC) & ~1u);
    g_assert_cmphex(cac_measure(CAC0, 3 << 1, 0 << 1 | 1, 10, 10000), ==, 0);
    writew(PRCR_S, 0xa501);
    writeb(MOSCCR, 0);
    clock_step(3000);
    /* MOCO 8 MHz against 24 MHz / 32: 10.67 cycles */
    g_assert_cmphex(readb(CAC0 + 4), ==, 2);
    g_assert_cmpuint(readw(CAC0 + 0xa), ==, 10);
}

static void pfs_write(uint32_t addr, uint32_t val)
{
    writeb(PWPR_S, 0x00);
    writeb(PWPR_S, 0x40);
    writel(addr, val);
    writeb(PWPR_S, 0x00);
    writeb(PWPR_S, 0x80);
}

static void test_port(void)
{
    qtest_system_reset(global_qtest);
    /* PWPR_S: B0WI after reset; PFSWE only after B0WI is cleared */
    g_assert_cmphex(readb(PWPR_S), ==, 0x80);
    writeb(PWPR_S, 0x40);
    g_assert_cmphex(readb(PWPR_S), ==, 0x00);
    writel(PF06PFS, 1 << 4);
    g_assert_cmphex(readl(PF06PFS), ==, 0);

    /* An input floats low; the pull-up makes it high. */
    g_assert_cmphex(readw(PORTF + 4) & 1 << 6, ==, 0);
    pfs_write(PF06PFS, 1 << 4);
    g_assert_cmphex(readw(PORTF + 4) & 1 << 6, ==, 1 << 6);
    g_assert_cmphex(readl(PF06PFS), ==, 1 << 4 | 1 << 1);

    /* An output: PDR, PODR, POSR and PORR; PIDR follows */
    writew(PORTF, 1 << 6);
    writew(PORTF + 2, 0);
    g_assert_cmphex(readw(PORTF + 4) & 1 << 6, ==, 0);
    writew(PORTF + 8, 1 << 6);
    g_assert_cmphex(readw(PORTF + 2), ==, 1 << 6);
    g_assert_cmphex(readw(PORTF + 4) & 1 << 6, ==, 1 << 6);
    g_assert_cmphex(readl(PF06PFS) & 7, ==, 7);
    writew(PORTF + 0xa, 1 << 6);
    g_assert_cmphex(readl(PORTF), ==, 1 << 6);
}

/* The level of PF05 (GTIOC8B) */
static bool pf05(void)
{
    return readw(PORTF + 4) & 1 << 5;
}

static void test_gptw(void)
{
    qtest_system_reset(global_qtest);
    /* GTCLKCR is set before the module stop is released. */
    writel(GTCLKCR, 1);
    writel(MSTPCRE, readl(MSTPCRE) & ~(1u << 31));
    g_assert_cmphex(readl(GTCLKCR), ==, 1);
    writel(GTCLKCR, 0);
    g_assert_cmphex(readl(GTCLKCR), ==, 1);

    /*
     * PCLKD = MOCO 8 MHz / 2 (TPCS 1): 250 ns per count, period 100
     * counts (25 us), high for GTCCRB = 30 counts (as rx74-hal's PWM)
     */
    g_assert_cmphex(readl(GPTW8 + 0x64), ==, UINT32_MAX);
    writel(GPTW8 + 0x2c, 1 << 23);
    writel(GPTW8 + 0x30, 1 | 2 << 24);
    writel(GPTW8 + 0x34, 1 << 24 | 9 << 16);
    writel(GPTW8 + 0x40, 1 << 18);
    writel(GPTW8 + 0x64, 99);
    writel(GPTW8 + 0x50, 0);
    writel(GPTW8 + 0x58, 30);
    writel(GPTW8 + 0x48, 0);
    writel(GPTW8 + 0x2c, 1 << 23 | 1);
    pfs_write(PF05PFS, 3 << 24 | 1 << 16);
    g_assert_false(pf05());

    /* Duty 0 % for the first cycle, then GTCCRE = 30 from the cycle end */
    writel(GPTW8 + 0x30, 1);
    clock_step(1000);
    g_assert_false(pf05());
    g_assert_cmpuint(readl(GPTW8 + 0x48), ==, 4);
    clock_step(24000);
    g_assert_true(pf05());
    g_assert_cmpuint(readl(GPTW8 + 0x50), ==, 30);
    clock_step(7000);
    g_assert_true(pf05());
    clock_step(500);
    g_assert_false(pf05());
    clock_step(17500 + 1000);
    g_assert_true(pf05());

    /* 100 %, then stopped: OBDFLT, low */
    writel(GPTW8 + 0x30, 1 | 3 << 24);
    clock_step(25000);
    g_assert_true(pf05());
    clock_step(20000);
    g_assert_true(pf05());
    writel(GPTW8 + 0x2c, 1 << 23);
    g_assert_false(pf05());

    /* GTWP */
    writel(GPTW8, 0xa501);
    writel(GPTW8 + 0x64, 9);
    g_assert_cmpuint(readl(GPTW8 + 0x64), ==, 99);
    writel(GPTW8, 0xa500);
    writel(GPTW8 + 0x64, 9);
    g_assert_cmpuint(readl(GPTW8 + 0x64), ==, 9);

    /*
     * GTCNT above GTPR counts on to the overflow: the compare match at
     * 110 comes, no cycle end there. TPCS 0: 125 ns per count; GTIOB
     * goes high at a compare match and keeps its level at a cycle end.
     */
    writel(GPTW8 + 0x30, 1);
    writel(GPTW8 + 0x34, 1 << 24 | 2 << 16);
    writel(GPTW8 + 0x40, 0);
    writel(GPTW8 + 0x64, 50);
    writel(GPTW8 + 0x50, 110);
    writel(GPTW8 + 0x48, 100);
    writel(GPTW8 + 0x2c, 1);
    clock_step(1000);
    g_assert_false(pf05());
    g_assert_cmpuint(readl(GPTW8 + 0x48), ==, 108);
    clock_step(500);
    g_assert_true(pf05());
    g_assert_cmpuint(readl(GPTW8 + 0x48), ==, 112);

    /* A new TPCS while running moves the next compare match. */
    writel(GPTW8 + 0x2c, 0);
    writel(GPTW8 + 0x34, 1 << 24 | 2 << 16);
    writel(GPTW8 + 0x64, 1000);
    writel(GPTW8 + 0x50, 100);
    writel(GPTW8 + 0x48, 0);
    writel(GPTW8 + 0x2c, 10 << 23 | 1);
    g_assert_false(pf05());
    writel(GPTW8 + 0x2c, 1);
    clock_step(12000);
    g_assert_false(pf05());
    clock_step(1000);
    g_assert_true(pf05());
    writel(GPTW8 + 0x2c, 0);

    /* GTIOC14B on P807 (LED2): forced 100 %, then stopped */
    writel(GPTW14 + 0x30, 1 | 3 << 24);
    writel(GPTW14 + 0x34, 1 << 24 | 9 << 16);
    writel(GPTW14 + 0x64, 99);
    writel(GPTW14 + 0x2c, 1);
    pfs_write(P807PFS, 3 << 24 | 1 << 16);
    clock_step(1000);
    g_assert_cmphex(readw(PORT8 + 4) & 1 << 7, ==, 1 << 7);
    g_assert_false(pf05());
    writel(GPTW14 + 0x2c, 0);
    g_assert_cmphex(readw(PORT8 + 4) & 1 << 7, ==, 0);
}

static void qom_set_int(const char *path, const char *prop, int64_t val)
{
    QDict *r = qmp("{'execute': 'qom-set', 'arguments': {'path': %s, "
                   "'property': %s, 'value': %" PRId64 "}}", path, prop, val);

    g_assert(qdict_haskey(r, "return"));
    qobject_unref(r);
}

/* Converts virtual channel 0 in scan group 0; the data register `dr` */
static uint32_t adc_convert(uint32_t chcr, uint32_t fmt, uint32_t dr)
{
    writel(ADC + 0x600, 1 | chcr);
    writel(ADC + 0x60c, fmt);
    writel(ADC + 0xc20, 1);
    /* 14 states of ADCLK = MOCO 8 MHz: 1.75 us */
    clock_step(1700);
    g_assert_cmphex(readl(ADC + 0xd50), ==, 0);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 1);
    clock_step(100);
    g_assert_cmphex(readl(ADC + 0xd50), ==, 1);
    writel(ADC + 0xd54, 1);
    g_assert_cmphex(readl(ADC + 0xd50), ==, 0);
    return readl(dr);
}

static void test_adc(void)
{
    qtest_system_reset(global_qtest);
    /* ADCLK = ADCCLK = MOCO (ADCCKCR after reset) */
    writel(MSTPCRD, readl(MSTPCRD) & ~(7u << 20));
    g_assert_cmphex(readl(ADC + 4), ==, 0);
    writel(ADC, 1);
    g_assert_cmphex(readl(ADC + 4), ==, 1);
    writel(ADC + 0x48, 1);
    writel(ADC + 0x240, 8);
    writel(ADC + 0x260, 6);

    /* The calibration */
    writel(ADC + 0xc00, 3);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 1 << 16);
    clock_step(100 * 1000);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 0);
    g_assert_cmphex(readl(ADC + 0xc98), ==, 1);
    g_assert_cmphex(readl(ADC + 0xc88), ==, 0);

    /* AN003 at 1.65 V of 3.3 V: 12 bits unsigned, 16 bits signed */
    qom_set_int("/machine/mcu/adc", "an3-uv", 1650000);
    g_assert_cmphex(adc_convert(3 << 8, FMT12U, ADDR0 + 12), ==, 0x800);
    g_assert_cmphex(adc_convert(3 << 8, 0, ADDR0 + 12), ==, 0x4000);
    qom_set_int("/machine/mcu/adc", "an3-uv", 3300000);
    g_assert_cmphex(adc_convert(3 << 8, FMT12U, ADDR0 + 12), ==, 0xfff);

    /* Self-diagnosis, differential: 0, -VREFH0, +VREFH0 */
    writel(ADC + 0x200, 4);
    g_assert_cmphex(adc_convert(0x60 << 8 | 1 << 15, 0, ADEXDR0), ==, 0);
    writel(ADC + 0x200, 5);
    g_assert_cmphex(adc_convert(0x60 << 8 | 1 << 15, 0, ADEXDR0), ==, 0x8000);
    writel(ADC + 0x200, 6);
    g_assert_cmphex(adc_convert(0x60 << 8 | 1 << 15, 0, ADEXDR0), ==, 0x7fff);
    writel(ADC + 0x200, 0);

    /* The internal reference: 0.8 V */
    writel(ADC + 0x320, 1);
    g_assert_cmpuint(adc_convert(0x65 << 8, FMT12U, ADEXDR0 + 20), ==, 992);
    writel(ADC + 0x320, 0);

    /*
     * The temperature sensor, on the line through TSCDR (125 °C) and
     * TSCDR2 (-40 °C): 1047 at 25 °C, 1382 at 125 °C; 0 while off
     */
    g_assert_cmpuint(readl(TSCDR), ==, 1382);
    g_assert_cmpuint(readl(TSCDR + 4), ==, 830);
    g_assert_cmpuint(adc_convert(0x64 << 8, FMT12U, ADEXDR0 + 16), ==, 0);
    writeb(TSCR, 0x80);
    writeb(TSCR, 0x90);
    g_assert_cmpuint(adc_convert(0x64 << 8, FMT12U, ADEXDR0 + 16), ==, 1047);
    qom_set_int("/machine/mcu/temps", "temperature", 125000);
    g_assert_cmpuint(adc_convert(0x64 << 8, FMT12U, ADEXDR0 + 16), ==, 1381);
    writeb(TSCR, 0);

    /* D/A converter 0 through its internal output */
    writel(DAC0 + 4, 1u << 31);
    writew(DAC0, 0xc00);
    g_assert_cmphex(adc_convert(0x68 << 8, FMT12U, ADEXDR0 + 32), ==, 0);
    writel(DAC0 + 4, 1u << 31 | 1);
    g_assert_cmphex(adc_convert(0x68 << 8, FMT12U, ADEXDR0 + 32), ==, 0xc00);
    /* DAOUTDIS stays while the channel converts. */
    writel(DAC0 + 4, 1);
    g_assert_cmphex(readl(DAC0 + 4), ==, 1u << 31 | 1);

    /* Two channels: each takes its input when its own conversion ends. */
    qom_set_int("/machine/mcu/adc", "an3-uv", 1650000);
    qom_set_int("/machine/mcu/adc", "an4-uv", 1650000);
    writel(ADC + 0x600, 1 | 3 << 8);
    writel(ADC + 0x60c, FMT12U);
    writel(ADC + 0x610, 1 | 4 << 8);
    writel(ADC + 0x61c, FMT12U);
    writel(ADC + 0xc20, 1);
    clock_step(1800);
    g_assert_cmphex(readl(ADDR0 + 12), ==, 0x800);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 1);
    qom_set_int("/machine/mcu/adc", "an3-uv", 3300000);
    qom_set_int("/machine/mcu/adc", "an4-uv", 3300000);
    clock_step(1800);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 0);
    g_assert_cmphex(readl(ADC + 0xd50), ==, 1);
    writel(ADC + 0xd54, 1);
    g_assert_cmphex(readl(ADDR0 + 12), ==, 0x800);
    g_assert_cmphex(readl(ADDR0 + 16), ==, 0xfff);
    writel(ADC + 0x610, 0);

    /* ADCCKCR.CKSREQ stops ADCLK until it is cleared. */
    writew(PRCR_S, 0xa501);
    writeb(ADCCKCR, 0x41);
    g_assert_cmphex(readb(ADCCKCR), ==, 0xc1);
    g_assert_cmphex(readl(ADC + 4), ==, 0);
    writeb(ADCCKCR, 0x01);
    writew(PRCR_S, 0xa500);
    writel(ADC, 1);
    g_assert_cmphex(readl(ADC + 4), ==, 1);

    /* A scan group that is not enabled does not start. */
    writel(ADC + 0x48, 0);
    writel(ADC + 0xc20, 1);
    g_assert_cmphex(readl(ADC + 0xc80), ==, 0);
}

static void test_swint(void)
{
    qtest_system_reset(global_qtest);
    writeb(ICU_SWINTR, 1);
    g_assert_cmphex(readb(ICU_IR(27)), ==, 1);
    g_assert_cmphex(readb(ICU_IR(26)), ==, 0);
    writeb(ICU_SWINT2R, 1);
    g_assert_cmphex(readb(ICU_IR(26)), ==, 1);
}

static void test_icu_reset(void)
{
    qtest_system_reset(global_qtest);
    writeb(ICU_SWINTR, 1);
    writeb(ICU_IER(27), 1 << 3);
    writeb(ICU_IPR(3), 5);
    qtest_system_reset(global_qtest);
    g_assert_cmphex(readb(ICU_IR(27)), ==, 0);
    g_assert_cmphex(readb(ICU_IER(27)), ==, 0);
    g_assert_cmphex(readb(ICU_IPR(3)), ==, 0);
}

int main(int argc, char **argv)
{
    int ret;

    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/rx74m/sysc/protection", test_protection);
    qtest_add_func("/rx74m/cmt/clock", test_cmt_clock);
    qtest_add_func("/rx74m/cmt/irq", test_cmt_irq);
    qtest_add_func("/rx74m/cmtw", test_cmtw);
    qtest_add_func("/rx74m/cac", test_cac);
    qtest_add_func("/rx74m/port", test_port);
    qtest_add_func("/rx74m/gptw", test_gptw);
    qtest_add_func("/rx74m/adc", test_adc);
    qtest_add_func("/rx74m/icu/swint", test_swint);
    qtest_add_func("/rx74m/icu/reset", test_icu_reset);

    qtest_start("-machine ek-rx74m");
    ret = g_test_run();
    qtest_end();

    return ret;
}
