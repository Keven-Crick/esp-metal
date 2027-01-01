/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Zero-SDK ESP32-P4 (RV32IMAFC) boot sequence:
 *   1. Disarm TIMG0/TIMG1 MWDT, LP_WDT (RWDT), and SWD (Super Watchdog).
 *   2. Put HP CPU on the 40 MHz crystal and enable LP_I2C_ANA_MST, at 160 MHz from a PLL
 *      (allowlisted blocks only: CPLL 0x67, SAR_ADC 0x69, BIAS 0x6A, DIG_REG 0x6D).
 *   3. Configure HP/LP regulator bias and internal DCDC per factory eFuse values, then start and
 *      calibrate CPLL (360 MHz universal across rev0..rev3+, or 400 MHz when CPU_MHZ == 400).
 *      Switch HP root clock to CPLL only after verified calibration done + frequency readback
 *      match + no UDF/OVF; otherwise stay on 40 MHz XTAL, emit the log, and halt cleanly.
 *   4. Start SYSTIMER (16 MHz -> 1 us ticks) and native USB-Serial/JTAG (0x500D2000).
 *   5. Read Flash JEDEC ID via SPIMEM1 (0x5008D000) and verify Flash XIP when TARGET=flash.
 *
 * Register definitions and HAL step order follow Espressif ESP32-P4 TRM and public ESP-IDF
 * headers (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32p4/register/hw_ver3/soc/{hp_sys_clkrst,lp_clkrst,lp_system,lpperi,
 *     lp_i2c_ana_mst,pmu,lp_wdt,timer_group,spi1_mem_c,efuse}_reg.h
 *   - components/soc/esp32p4/include/soc/{regi2c_cpll,regi2c_dig_reg,regi2c_bias}.h
 *   - components/esp_hal_clock/esp32p4/include/hal/clk_tree_ll.h
 *   - components/esp_hal_regi2c/esp32p4/{include/hal/regi2c_ctrl_ll.h,regi2c_impl.c}
 *   - components/esp_hal_wdt/esp32p4/include/hal/lpwdt_ll.h
 *   - components/esp_hw_support/port/esp32p4/{rtc_clk,rtc_clk_init,pmu_param}.c
 *   - components/bootloader_support/src/esp32p4/bootloader_esp32p4.c
 *
 * Evidence status: L2 (compile, disassembly, ROM-call, and image-format verified only;
 * not yet executed on physical ESP32-P4 silicon). */
#include "ebm_p4.h"

static u32 g_jedec;
static u32 g_flash_bytes;

u32 cycles(void)
{
    /* Standard RISC-V mcycle CSR (0xB00; !SOC_CPU_HAS_CSR_PC on ESP32-P4, rv_utils.h:122-140). */
    u32 t;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t) :: "memory");
    return t;
}

void delay_us(u32 us)
{
    u32 t = cycles();
    u32 wait = us * (u32)CPU_MHZ;
    while ((u32)(cycles() - t) < wait) {}
}

/* Sends the rest of the log, then keeps discarding USB input so host bytes left unread across a
 * USB disconnect do not stall the Serial/JTAG OUT endpoint on reconnect. */
void halt(void)
{
    last_log();
    for (;;) if (REG(P4_USJ_EP1_CONF) & 4u) (void)REG(P4_USJ_EP1);
}

u32 p4_chip_rev(void)
{
    /* EFUSE_RD_MAC_SYS_2_REG (0x5012D04C): MINOR=[3:0], MAJOR_LO=[5:4], MAJOR_HI=BIT23
     * (efuse_reg.h:817-894, efuse_ll.h:81-90, esptool esp32p4.py:152-159). */
    u32 w2 = REG(P4_EFUSE_MAC_SYS_2);
    u32 minor = w2 & 0x0Fu;
    u32 major = (((w2 >> 23) & 1u) << 2) | ((w2 >> 4) & 3u);
    return (major << 8) | minor;
}

static u32 chip_rev_decimal(void)
{
    u32 r = p4_chip_rev();
    return ((r >> 8) & 0xFFu) * 100u + (r & 0xFFu);
}

static u32 disarm_watchdogs(void)
{
    u32 bad = 0u;

    /* Enable TIMG0 & TIMG1 APB + WDT clocks, release resets (hp_sys_clkrst_reg.h). */
    REG(P4_HP_SOC_CLK_CTRL2) |= P4_BIT(21) | P4_BIT(22);
    REG(P4_HP_RST_EN1)       &= ~(P4_BIT(6) | P4_BIT(7));
    REG(P4_HP_PERI_CLK_CTRL20) |= P4_BIT(30); /* TIMG0 WDT_CLK_EN */
    REG(P4_HP_PERI_CLK_CTRL21) |= P4_BIT(28); /* TIMG1 WDT_CLK_EN */
    p4_fence();

    /* Disarm MWDT0 (0x500C2000) & MWDT1 (0x500C3000):
     * WDTWPROTECT=+0x64 (0x50D83AA1), WDTCONFIG0=+0x48
     * (WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT14, CONF_UPDATE_EN=BIT22; timer_group_reg.h:318-482). */
    static const u32 tgs[2] = { P4_TIMG0_BASE, P4_TIMG1_BASE };
    for (u32 i = 0u; i < 2u; ++i) {
        u32 p = tgs[i];
        REG(p + 0xFCu) |= P4_BIT(31); /* TIMG_CLK_EN */
        REG(p + 0x64u) = P4_WDT_WKEY;
        u32 c = (REG(p + 0x48u) & ~(P4_BIT(31) | P4_BIT(14))) | P4_BIT(22);
        REG(p + 0x48u) = c;
        REG(p + 0x64u) = 0u;
        p4_fence();
        bad |= REG(p + 0x48u) & (P4_BIT(31) | P4_BIT(14));
    }

    /* Disarm LP_WDT / RWDT (0x50116000):
     * WPROTECT=+0x18 (0x50D83AA1), CONFIG0=+0x00 (WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT12; lp_wdt_reg.h). */
    REG(P4_LP_WDT_WPROTECT) = P4_WDT_WKEY;
    REG(P4_LP_WDT_CONFIG0) &= ~(P4_BIT(31) | P4_BIT(12));
    REG(P4_LP_WDT_WPROTECT) = 0u;
    p4_fence();
    bad |= REG(P4_LP_WDT_CONFIG0) & (P4_BIT(31) | P4_BIT(12));

    /* Disarm Super Watchdog / SWD (0x5011601C..20):
     * SWD_WPROTECT=+0x20 (0x50D83AA1; lpwdt_ll.h:27), SWD_CONFIG=+0x1C
     * (SWD_DISABLE=BIT30, SWD_AUTO_FEED_EN=BIT18, SWD_FEED=BIT31; lp_wdt_reg.h:170-217). */
    REG(P4_LP_WDT_SWD_WPROTECT) = P4_WDT_WKEY;
    REG(P4_LP_WDT_SWD_CONFIG) = (REG(P4_LP_WDT_SWD_CONFIG) & ~P4_BIT(31)) | P4_BIT(30) | P4_BIT(18);
    REG(P4_LP_WDT_SWD_WPROTECT) = 0u;
    p4_fence();
    bad |= (~REG(P4_LP_WDT_SWD_CONFIG)) & P4_BIT(30);

    return bad;
}

void p4_i2c_ana_init(void)
{
    /* Clock on, then a reset (lpperi_reg.h:97,233, regi2c_ctrl_ll.h:26-52). It frees a master that hangs. */
    REG(P4_LPPERI_CLK_EN)   |= P4_BIT(27);
    REG(P4_LPPERI_RESET_EN) |= P4_BIT(26);
    REG(P4_LPPERI_RESET_EN) &= ~P4_BIT(26);
    p4_fence();

    /* 160 MHz before the first transfer, as in ESP-IDF (bootloader_esp32p4.c:92-93, regi2c_ctrl_ll.h:63-66). From the
     * crystal, transfers hung on a real ESP32-C6. This bit belongs to the master itself, so it comes after the reset. */
    REG(P4_I2C_ANA_CLK160M) |= P4_BIT(0);
    p4_fence();
}

/* Select allowlisted analog I2C block in LP_I2C_ANA_MST_ANA_CONF2_REG (regi2c_impl.c:83-117).
 * Fail-closed: only CPLL (0x67), SAR_ADC (0x69), BIAS (0x6A), and DIG_REG (0x6D) are permitted. */
static int i2c_ana_select(u8 block)
{
    u32 sel_bit = 0u;
    if (block == P4_I2C_BLK_CPLL)         sel_bit = P4_BIT(11);
    else if (block == P4_I2C_BLK_SAR_ADC) sel_bit = P4_BIT(7);
    else if (block == P4_I2C_BLK_BIAS)    sel_bit = P4_BIT(12);
    else if (block == P4_I2C_BLK_DIG_REG) sel_bit = P4_BIT(10);
    else return 0;

    REG(P4_I2C_ANA_CONF2) = 0u;
    REG(P4_I2C_ANA_CONF1) = 0u;
    REG(P4_I2C_ANA_CONF2) = sel_bit;
    p4_fence();
    return 1;
}

static int i2c_ana_wait_idle(void)
{
    u32 t0 = cycles();
    u32 lim = (u32)CPU_MHZ * 2000u;
    while (REG(P4_I2C_ANA_I2C0_CTRL) & P4_BIT(25)) { /* LP_I2C_ANA_MST_I2C0_BUSY */
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    return 1;
}

u8 p4_i2c_ana_read(u8 block, u8 reg)
{
    if (!i2c_ana_select(block)) return 0u;
    if (!i2c_ana_wait_idle()) return 0u;
    REG(P4_I2C_ANA_I2C0_CTRL) = ((u32)reg << 8) | (u32)block;
    p4_fence();
    if (!i2c_ana_wait_idle()) return 0u;
    return (u8)((REG(P4_I2C_ANA_I2C0_CTRL) >> 16) & 0xFFu);
}

int p4_i2c_ana_write(u8 block, u8 reg, u8 val)
{
    if (!i2c_ana_select(block)) return 0;
    if (!i2c_ana_wait_idle()) return 0;
    REG(P4_I2C_ANA_I2C0_CTRL) = P4_BIT(24) | ((u32)val << 16) | ((u32)reg << 8) | (u32)block;
    p4_fence();
    return i2c_ana_wait_idle();
}

int p4_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val)
{
    if (msb > 7u || lsb > msb) return 0;
    u8 cur = p4_i2c_ana_read(block, reg);
    u32 width = (u32)(msb - lsb + 1u);
    u32 field_mask = ((1u << width) - 1u) << lsb;
    u8 next = (u8)((cur & ~field_mask) | (((u32)val << lsb) & field_mask));
    return p4_i2c_ana_write(block, reg, next);
}

/* Configure HP/LP core regulator bias and internal DCDC per ESP-IDF rtc_clk_init.c:48-88,
 * pmu_param.c:332-373, and bootloader_esp32p4.c:103-104. Must run on 40 MHz XTAL (so on
 * 360 MHz builds, delay_us() waits are conservatively 9x longer than nominal).
 * Returns (dcm_vset << 16) | (lp_dbias << 8) | hp_dbias. */
static u32 p4_core_voltage(void)
{
    const u32 w2 = REG(P4_EFUSE_MAC_SYS_2);
    const u32 blk_ver = (((w2 >> 11) & 3u) * 100u) + ((w2 >> 8) & 7u);
    const u32 w4 = (blk_ver >= 2u && blk_ver != 100u) ? REG(P4_EFUSE_MAC_SYS_4) : 0u;
    const u32 hp_ef = (w4 >> 16) & 0x0Fu;
    const u32 lp_ef = (w4 >> 20) & 0x0Fu;

    u32 hp_dbias = hp_ef ? (hp_ef + 16u) : 24u; /* HP_CALI_ACTIVE_DBIAS_DEFAULT = 24 */
    u32 lp_dbias = lp_ef ? (lp_ef + 20u) : 29u; /* LP_CALI_ACTIVE_DBIAS_DEFAULT = 29 */
    if (hp_dbias > 31u) hp_dbias = 31u;
    if (lp_dbias > 31u) lp_dbias = 31u;

    /* Analog bias / regulator hand-over to PMU (rtc_clk_init.c:48-56, bootloader_esp32p4.c:103-104). */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_BIAS, 0u, 7u, 4u, 10u);    /* I2C_BIAS_DREG_1P1 */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_BIAS, 1u, 3u, 0u, 10u);    /* I2C_BIAS_DREG_1P1_PVT */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_DIG_REG, 10u, 1u, 0u, 3u); /* FORCE_DIG_DREG | FORCE_RTC_DREG */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_DIG_REG, 13u, 3u, 2u, 0u); /* XPD_DIG_REG=0 | XPD_RTC_REG=0 */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_BIAS, 4u, 3u, 0u, 0u);     /* clear OR_FORCE_XPD_* */

    /* Program HP/LP LDO dbias and switch HP core supply to internal DCDC (rtc_clk_init.c:60-88). */
    REG(P4_PMU_HP_ACT_REGULATOR0) = (REG(P4_PMU_HP_ACT_REGULATOR0) & ~(31u << 27)) |
                                    (hp_dbias << 27) | P4_BIT(18);
    REG(P4_PMU_HP_SLP_LP_REG0) = (REG(P4_PMU_HP_SLP_LP_REG0) & ~(31u << 27)) | (lp_dbias << 27);

    u32 pvt_vset = (REG(P4_PMU_HP_ACT_REGULATOR0) >> 9) & 31u;
    u32 dcm_vset = (pvt_vset > 27u) ? pvt_vset : 27u; /* HP_CALI_ACTIVE_DCM_VSET_DEFAULT = 27 (~1.25 V) */
    const u32 rev_dec = chip_rev_decimal();
    if (rev_dec >= 301u) REG(P4_PMU_DCM_CTRL) |= P4_BIT(11); /* PMU_DCDC_FB_RES_FORCE_PD (ECO6/7) */

    REG(P4_PMU_DCM_CTRL) = (REG(P4_PMU_DCM_CTRL) & ~P4_BIT(7)) | P4_BIT(0); /* DONE_FORCE=0, ON_REQ=1 */
    REG(P4_PMU_PWR_DCDC_SWITCH) &= ~(P4_BIT(0) | P4_BIT(1));                /* FORCE_PU=0, FORCE_PD=0 */
    REG(P4_PMU_HP_ACT_BIAS) = (REG(P4_PMU_HP_ACT_BIAS) & ~(31u << 18)) | (dcm_vset << 18);
    REG(P4_PMU_HP_ACT_REGULATOR0) |= P4_BIT(14); /* PMU_DIG_REGULATOR0_DBIAS_SEL */
    p4_fence();
    delay_us(1000u);

    if (rev_dec >= 301u) {
        REG(P4_LP_SYS_CTRL) = (REG(P4_LP_SYS_CTRL) & ~(0xFFu << 21)) | (0xEFu << 21);
        REG(P4_PMU_DCM_CTRL) &= ~P4_BIT(11);
        p4_fence();
        delay_us(10u);
    }
    REG(P4_PMU_HP_ACT_REGULATOR0) &= ~P4_BIT(18); /* HP LDO XPD=0 once DCDC carries HP core */
    p4_fence();
    return (dcm_vset << 16) | (lp_dbias << 8) | hp_dbias;
}

static void bus_update(void)
{
    REG(P4_HP_ROOT_CLK_CTRL0) |= P4_BIT(4); /* HP_SYS_CLKRST_REG_SOC_CLK_DIV_UPDATE */
    u32 t0 = cycles();
    u32 lim = (u32)CPU_MHZ * 200u;
    while (REG(P4_HP_ROOT_CLK_CTRL0) & P4_BIT(4)) {
        if ((u32)(cycles() - t0) >= lim) break;
    }
    p4_fence();
}

/* 0: XTAL (40 MHz), 1: CPLL (360/400 MHz), 2: RC_FAST (20 MHz). */
static void clock_source(u32 source)
{
    REG(P4_LP_HP_CLK_CTRL) = (REG(P4_LP_HP_CLK_CTRL) & ~3u) | (source & 3u) | P4_BIT(2);
    p4_fence();
}

/* CPU, MEM, SYS, and APB at 40 MHz XTAL (div=1). Switch mux to XTAL first per rtc_clk.c:193-202. */
static void clock_setup_crystal(void)
{
    clock_source(0u);
    REG(P4_HP_ROOT_CLK_CTRL0) &= ~((0xFFu << 5) | (0xFFu << 13) | (0xFFu << 21));
    REG(P4_HP_ROOT_CLK_CTRL1) &= ~(0xFFu | (0xFFu << 24));
    REG(P4_HP_ROOT_CLK_CTRL2) &= ~(0xFFu << 16);
    bus_update();
}

#if CPU_MHZ != 40
/* Power up and calibrate CPLL (360 MHz default, or 400 MHz when CPU_MHZ == 400) from 40 MHz XTAL.
 * Must run on 40 MHz XTAL. Follows clk_tree_ll.h:98-102,375-453 and rtc_clk.c:154-172.
 * Returns (ready << 8) | status_reg8; ready is 1 ONLY when CAL_END asserted, neither UDF nor OVF
 * is set, and I2C_CPLL regs 2 & 3 read back the exact programmed divider values. */
static u32 start_cpll(void)
{
    /* Power up CPLL analog + I2C + ICG + root gate (clk_tree_ll.h:98-102, lp_clkrst_reg.h:840). */
    REG(P4_PMU_IMM_HP_CK_POWER) = P4_BIT(27) | P4_BIT(23); /* TIE_HIGH_XPD_CPLL | TIE_HIGH_XPD_CPLL_I2C */
    REG(P4_PMU_IMM_HP_CK_POWER) = P4_BIT(17);              /* TIE_HIGH_GLOBAL_CPLL_ICG */
    REG(P4_LP_HP_CLK_CTRL)     |= P4_BIT(26);              /* LP_CLKRST_HP_CPLL_400M_CLK_EN */
    p4_fence();
    delay_us(50u);

    /* Revision-aware CPLL feedback divider (clk_tree_ll.h:386-416; !ESP_CHIP_REV_ABOVE(rev, 1)
     * means rev < 1, i.e., ECO0 v0.0 uses 5/6; ECO1+ v0.1..v3.x swap bit2 & bit3 -> 9/10). */
    const u32 rev_dec = chip_rev_decimal();
    const u8 div7_0 = (CPU_MHZ == 400u)
        ? ((rev_dec < 1u) ? 6u : 10u)
        : ((rev_dec < 1u) ? 5u : 9u);
    const u8 lref = (5u << 4) | 0u;             /* oc_enb_fcal=0, dchgp=5, div_ref=0 */
    const u8 dcur = (1u << 6) | (3u << 4) | 3u; /* dlref=1, dhref=3, dcur=3 */

    REG(P4_HP_ANA_PLL_CTRL0) &= ~P4_BIT(3); /* REG_CPU_PLL_CAL_STOP = 0 (start calibration) */
    p4_fence();
    (void)p4_i2c_ana_write(P4_I2C_BLK_CPLL, 2u, lref);
    (void)p4_i2c_ana_write(P4_I2C_BLK_CPLL, 3u, div7_0);
    (void)p4_i2c_ana_write(P4_I2C_BLK_CPLL, 6u, dcur);

    const u32 t0 = cycles();
    u32 done = 0u;
    while (!(done = REG(P4_HP_ANA_PLL_CTRL0) & P4_BIT(2))) { /* REG_CPU_PLL_CAL_END */
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 1000u) break;
    }
    delay_us(20u);
    REG(P4_HP_ANA_PLL_CTRL0) |= P4_BIT(3); /* REG_CPU_PLL_CAL_STOP = 1 */
    p4_fence();

    /* Strict lock/calibration guard before SYSCLK switch:
     * reg 8 bits 4=UDF, 5=OVF; regs 2 & 3 verify the analog bus did not hang or read 0. */
    const u32 status = p4_i2c_ana_read(P4_I2C_BLK_CPLL, 8u);
    const u32 ready = (done != 0u) && !(status & 0x30u) &&
                      (p4_i2c_ana_read(P4_I2C_BLK_CPLL, 2u) == lref) &&
                      (p4_i2c_ana_read(P4_I2C_BLK_CPLL, 3u) == div7_0);
    return (ready << 8) | status;
}

/* Upscale dividers in strict APB -> SYS -> MEM -> CPU order (rtc_clk.c:292-315) so MEM_CLK <= 200 MHz
 * and APB_CLK <= 100 MHz hold at every step:
 *   CPLL 360 MHz -> CPU /1 (360 MHz) -> MEM /2 (180 MHz) -> SYS /1 (180 MHz) -> APB /2 (90 MHz)
 *   CPLL 400 MHz -> CPU /1 (400 MHz) -> MEM /2 (200 MHz) -> SYS /1 (200 MHz) -> APB /2 (100 MHz) */
static void clock_setup_cpll(void)
{
    REG(P4_HP_ROOT_CLK_CTRL2) = (REG(P4_HP_ROOT_CLK_CTRL2) & ~(0xFFu << 16)) | (1u << 16); /* APB /2 */
    bus_update();
    REG(P4_HP_ROOT_CLK_CTRL1) = (REG(P4_HP_ROOT_CLK_CTRL1) & ~(0xFFu << 24)) | (0u << 24); /* SYS /1 */
    bus_update();
    REG(P4_HP_ROOT_CLK_CTRL1) = (REG(P4_HP_ROOT_CLK_CTRL1) & ~0xFFu) | 1u;                 /* MEM /2 */
    bus_update();
    REG(P4_HP_ROOT_CLK_CTRL0) &= ~((0xFFu << 5) | (0xFFu << 13) | (0xFFu << 21));          /* CPU /1 */
    bus_update();

    clock_source(1u); /* SOC_CPU_CLK_SRC_CPLL */
}
#endif

static u32 read_flash_jedec(void)
{
    /* SPIMEM1 (0x5008D000) CS0 user command 0x9F (24-bit JEDEC ID), restoring all regs.
     * ESP32-P4 uses dedicated MSPI pins (SOC_MSPI_HAS_INDEPENT_IOMUX=1), not GPIO0..54.
     * Anchor: components/soc/esp32p4/register/hw_ver3/soc/spi1_mem_c_reg.h. */
    const u32 spi = P4_SPIMEM1_BASE;
    REG(P4_HP_SOC_CLK_CTRL0) |= P4_BIT(30); /* REG_FLASH_SYS_CLK_EN */
    p4_fence();

    u32 sv_misc = REG(spi + 0x34u);
    u32 sv_ctrl = REG(spi + 0x08u);
    u32 sv_clk  = REG(spi + 0x14u);
    u32 sv_user = REG(spi + 0x18u);
    u32 sv_cmd  = REG(spi + 0x20u);
    u32 sv_len  = REG(spi + 0x28u);
    u32 sv_w0   = REG(spi + 0x58u);

    REG(spi + 0x34u) = (sv_misc & ~P4_BIT(0)) | P4_BIT(1); /* CS0 active, CS1 disabled */
    REG(spi + 0x08u) = P4_BIT(21) | P4_BIT(19) | P4_BIT(18); /* WP_REG | D_POL | Q_POL */
    REG(spi + 0x14u) = 0x00070307u; /* conservative slow SPI clock */
    REG(spi + 0x18u) = P4_BIT(31) | P4_BIT(28); /* USR_COMMAND | USR_MISO */
    REG(spi + 0x20u) = (7u << 28) | 0x9Fu; /* 8-bit opcode 0x9F */
    REG(spi + 0x28u) = 23u; /* 24-bit MISO read */
    REG(spi + 0x58u) = 0u;
    p4_fence();

    REG(spi + 0x00u) = P4_BIT(18); /* SPI1_MEM_C_USR */
    u32 t0 = cycles();
    int timed_out = 0;
    while (REG(spi + 0x00u) & P4_BIT(18)) {
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 10000u) {
            timed_out = 1;
            break;
        }
    }
    u32 id = timed_out ? 0u : (REG(spi + 0x58u) & 0x00FFFFFFu);

    REG(spi + 0x08u) = sv_ctrl;
    REG(spi + 0x14u) = sv_clk;
    REG(spi + 0x18u) = sv_user;
    REG(spi + 0x20u) = sv_cmd;
    REG(spi + 0x28u) = sv_len;
    REG(spi + 0x58u) = sv_w0;
    REG(spi + 0x34u) = sv_misc;
    p4_fence();

    u32 exp = (id >> 16) & 0xFFu;
    if ((id & 0xFFu) != 0u && (id & 0xFFu) != 0xFFu && exp >= 19u && exp <= 28u) {
        g_flash_bytes = 1u << exp;
    }
    g_jedec = id;
    return id;
}

u32 flash_bytes(void)
{
    return g_flash_bytes;
}

void boot(void)
{
    u32 bad     = disarm_watchdogs();
    u32 clk_in  = REG(P4_LP_HP_CLK_CTRL);
    u32 r0_in   = REG(P4_HP_ROOT_CLK_CTRL0);
    u32 r1_in   = REG(P4_HP_ROOT_CLK_CTRL1);
    u32 r2_in   = REG(P4_HP_ROOT_CLK_CTRL2);
    u32 rst     = (REG(P4_LP_RESET_CAUSE) >> 7) & 0x3Fu; /* HPCORE0_RESET_CAUSE [12:7] */

    clock_setup_crystal(); /* after a reset the CPU may still be on CPLL */
    p4_i2c_ana_init();
    const u32 volts = p4_core_voltage();
#if CPU_MHZ == 40
    const u32 clock_ok = 1u; /* this build runs directly from 40 MHz XTAL */
#else
    const u32 pll = start_cpll(), clock_ok = pll >> 8;
    if (clock_ok) clock_setup_cpll();
#endif
    p4_systimer_init();
    serial_init();
    save_log();

    line("mode_flash", (u32)HF);
    line("chip_rev", p4_chip_rev());
    line("reset", rst);
    line("wdt_bad", bad);
    line("vcore", volts);
#if CPU_MHZ != 40
    line("pll_status", pll);
#endif
    line("clk_in", clk_in);
    line("r0_in", r0_in);
    line("r1_in", r1_in);
    line("r2_in", r2_in);
    line("clk", REG(P4_LP_HP_CLK_CTRL));
    line("r0", REG(P4_HP_ROOT_CLK_CTRL0));
    line("r1", REG(P4_HP_ROOT_CLK_CTRL1));
    line("r2", REG(P4_HP_ROOT_CLK_CTRL2));
    line("jedec_le", read_flash_jedec());
    line("bytes", g_flash_bytes);

#if HF
    line("ts_raw", temperature());
    int ok = xip_test();
    line("xip", (u32)ok);
    if (!ok) halt();
#endif
    if (bad || !clock_ok) halt();

    main();
    flush();
    halt();
}
