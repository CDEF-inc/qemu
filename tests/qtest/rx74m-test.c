/*
 * QTest testcases for the RX74M's clocks, module stop, timers and ICU
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "libqtest-single.h"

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
    qtest_add_func("/rx74m/icu/swint", test_swint);
    qtest_add_func("/rx74m/icu/reset", test_icu_reset);

    qtest_start("-machine ek-rx74m");
    ret = g_test_run();
    qtest_end();

    return ret;
}
