/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Zero-SDK ESP32-C6 (RV32IMAC) boot sequence:
 *   1. Disarm TIMG0/TIMG1 MWDT, LP_WDT (RWDT), and SWD (Super Watchdog).
 *   2. Put the CPU on the 40 MHz crystal and enable Modem/LPCON ICG and I2C_ANA_MST, at 160 MHz from the PLL
 *      (strictly BBPLL 0x66, SAR 0x69 and the voltage regulators 0x6D).
 *   3. Set the core voltage that the factory stored, then start the 480 MHz PLL. Only if the PLL is ready, switch to
 *      160 MHz CPU / 40 MHz AHB / 40 MHz APB. Otherwise stay on the crystal, send the log and stop.
 *   4. Start SYSTIMER (16 MHz -> 1 us ticks) and native USB-Serial/JTAG (0x6000F000).
 *   5. Read Flash JEDEC ID via SPIMEM1 (0x60003000) and verify Flash XIP when TARGET=flash.
 *
 * Register definitions and HAL step order follow Espressif ESP32-C6 TRM and ESP-IDF v5.5.6
 * (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32c6/register/soc/{pcr,pmu,lp_wdt,timer_group,spi_mem,efuse,lp_clkrst,i2c_ana_mst}_reg.h
 *   - components/soc/esp32c6/include/modem/{modem_syscon_reg,modem_lpcon_reg}.h
 *   - components/soc/esp32c6/include/soc/regi2c_bbpll.h
 *   - components/hal/esp32c6/include/hal/{clk_tree_ll,mwdt_ll,lpwdt_ll,regi2c_ctrl_ll}.h
 *   - components/esp_hw_support/port/esp32c6/{rtc_clk,rtc_clk_init,pmu_init,pmu_param}.c and regi2c_impl.c
 *   - components/soc/esp32c6/include/soc/regi2c_dig_reg.h, hal/esp32c6/include/hal/efuse_ll.h */
#include "ebm_c6.h"

static u32 g_jedec;
static u32 g_flash_bytes;

u32 cycles(void)
{
    /* CSR 0x7E2 = CSR_PCCR_MACHINE (SOC_CPU_HAS_CSR_PC=1; rv_utils.h:48,126). */
    u32 t;
    __asm__ volatile("csrr %0, 0x7e2" : "=r"(t) :: "memory");
    return t;
}

void delay_us(u32 us)
{
    u32 t = cycles();
    u32 wait = us * (u32)CPU_MHZ;
    while ((u32)(cycles() - t) < wait) {}
}

/* Sends the rest of the log, then keeps discarding USB input. If bytes are unread when the link drops, the port
 * stays two packets behind afterwards: the board looks deaf to its host, and only a watchdog reset or a power cycle
 * helps. */
void halt(void)
{
    last_log();
    for (;;) if (REG(C6_USJ_EP1_CONF) & 4u) (void)REG(C6_USJ_EP1);
}

u32 c6_chip_rev(void)
{
    /* EFUSE_RD_MAC_SPI_SYS_3_REG (0x600B0850): MAJOR=[23:22], MINOR=[21:18] (efuse_reg.h:712-729). */
    u32 w3 = REG(C6_EFUSE_MAC_SPI_SYS_3);
    u32 minor = (w3 >> 18) & 0x0Fu;
    u32 major = (w3 >> 22) & 0x03u;
    return (major << 8) | minor;
}

static u32 disarm_watchdogs(void)
{
    u32 bad = 0u;

    /* Enable TIMG0 & TIMG1 APB + WDT clocks, release reset (pcr_reg.h:400,439,459,498). */
    REG(C6_PCR_TG0_CONF) = (REG(C6_PCR_TG0_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    REG(C6_PCR_TG1_CONF) = (REG(C6_PCR_TG1_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    REG(C6_PCR_TG0_WDT_CLK_CONF) |= C6_BIT(22);
    REG(C6_PCR_TG1_WDT_CLK_CONF) |= C6_BIT(22);
    c6_fence();

    /* Disarm MWDT0 (0x60008000) & MWDT1 (0x60009000):
     * WDTWPROTECT=+0x64 (key 0x50D83AA1), WDTCONFIG0=+0x48
     * (WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT14, CONF_UPDATE_EN=BIT22; timer_group_reg.h:175-261). */
    static const u32 tgs[2] = { C6_TIMG0_BASE, C6_TIMG1_BASE };
    for (u32 i = 0u; i < 2u; ++i) {
        u32 p = tgs[i];
        REG(p + 0xFCu) |= C6_BIT(31) | C6_BIT(29); /* TIMG_CLK_EN | TIMG_WDT_CLK_IS_ACTIVE */
        REG(p + 0x64u) = C6_WDT_WKEY;
        u32 c = (REG(p + 0x48u) & ~(C6_BIT(31) | C6_BIT(14))) | C6_BIT(22);
        REG(p + 0x48u) = c;
        REG(p + 0x64u) = 0u;
        c6_fence();
        bad |= REG(p + 0x48u) & (C6_BIT(31) | C6_BIT(14));
    }

    /* Disarm LP_WDT / RWDT (0x600B1C00):
     * WPROTECT=+0x18 (0x50D83AA1), CONFIG0=+0x00 (WDT_EN=BIT31, FLASHBOOT_MOD_EN=BIT12; lp_wdt_reg.h). */
    REG(C6_LP_WDT_WPROTECT) = C6_WDT_WKEY;
    REG(C6_LP_WDT_CONFIG0) &= ~(C6_BIT(31) | C6_BIT(12));
#if defined(BOOT_WATCHDOG_S)
    /* For the first runs on a board. The USB port takes its clock from the PLL that boot() starts below. If that fails, no PC can reset the board any more, and somebody
     * would have to unplug it. So this watchdog resets the whole chip after so many seconds, whatever happens. Nothing feeds it. */
    REG(C6_LP_WDT_BASE + 0x04u) = (BOOT_WATCHDOG_S) * 136000u >> (1u + (REG(0x600B0834u) >> 16 & 3u)); /* slow clock, about 136 kHz. An eFuse multiplies the first limit */
    REG(C6_LP_WDT_BASE + 0x14u) = C6_BIT(31);
    REG(C6_LP_WDT_CONFIG0) = C6_BIT(31) | 4u << 28 | 7u << 16 | 7u << 13; /* on, resets everything, with the longest pulses */
#endif
    REG(C6_LP_WDT_WPROTECT) = 0u;
    c6_fence();
#if !defined(BOOT_WATCHDOG_S)
    bad |= REG(C6_LP_WDT_CONFIG0) & (C6_BIT(31) | C6_BIT(12));
#endif

    /* Disarm Super Watchdog / SWD (0x600B1C1C..20):
     * SWD_WPROTECT=+0x20 (0x50D83AA1; lpwdt_ll.h:27), SWD_CONFIG=+0x1C
     * (SWD_DISABLE=BIT30, SWD_AUTO_FEED_EN=BIT18, SWD_FEED=BIT31; lp_wdt_reg.h:184-226). */
    REG(C6_LP_WDT_SWD_WPROTECT) = C6_WDT_WKEY;
    REG(C6_LP_WDT_SWD_CONFIG) = (REG(C6_LP_WDT_SWD_CONFIG) & ~C6_BIT(31)) | C6_BIT(30) | C6_BIT(18);
    REG(C6_LP_WDT_SWD_WPROTECT) = 0u;
    c6_fence();
    bad |= (~REG(C6_LP_WDT_SWD_CONFIG)) & C6_BIT(30);

    return bad;
}

void c6_modem_i2c_mst_enable(void)
{
    /* Power for the PLL and its settings, then its outputs (clk_tree_ll.h:76-81, pcr_reg.h:1766). This comes first, because
     * the bus takes its clock from the PLL, and a boot without USB may have left it off. */
    REG(C6_PMU_IMM_HP_CK_POWER) = C6_BIT(28) | C6_BIT(29) | C6_BIT(30);
    REG(C6_PMU_IMM_HP_CK_POWER) = C6_BIT(25);
    c6_fence();
    delay_us(50u);
    REG(C6_PCR_PLL_DIV_CLK_EN) |= 0x7Fu;
    c6_fence();

    /* Enable Modem APB clock in PCR (pcr_reg.h:1560). */
    REG(C6_PCR_MODEM_APB_CONF) = (REG(C6_PCR_MODEM_APB_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    c6_fence();

    /* Select active modem ICG code=2 in PMU and ungate MODEM_APB, LP_APB, and I2C_MST
     * (pmu_reg.h:94,1620,1677; modem_syscon_reg.h:151; modem_lpcon_reg.h:227). */
    REG(C6_PMU_HP_ACT_ICG_MODEM) = (REG(C6_PMU_HP_ACT_ICG_MODEM) & ~(3u << 30)) | (2u << 30);
    REG(C6_MODEM_SYSCON_BASE + 0x0Cu) |= (0xFu << 28);
    REG(C6_MODEM_LPCON_BASE + 0x20u)  |= (0xFu << 28) | (0xFu << 24);
    REG(C6_PMU_IMM_MODEM_ICG)         = C6_BIT(31);
    REG(C6_PMU_IMM_SLEEP_SYSCLK)      = C6_BIT(28);
    c6_fence();

    /* Clock for the analog I2C master (MODEM_LPCON_CLK_I2C_MST_SEL_160M, CLK_CONF BIT2, FORCE_ON BIT2; modem_lpcon_reg.h,
     * hal/regi2c_ctrl_ll.h). It has to be the 160 MHz of the PLL: from the crystal, the first transfer hung on a real chip,
     * and everything read 0. The reset (RST_CONF BIT2) frees a master that hangs. */
    REG(C6_MODEM_LPCON_BASE + 0x10u) |= C6_BIT(0);
    REG(C6_MODEM_LPCON_BASE + 0x18u) |= C6_BIT(2);
    REG(C6_MODEM_LPCON_BASE + 0x1Cu) |= C6_BIT(2);
    c6_fence();
    REG(C6_MODEM_LPCON_BASE + 0x24u) |= C6_BIT(2);
    REG(C6_MODEM_LPCON_BASE + 0x24u) &= ~C6_BIT(2);
    c6_fence();
}

/* Select I2C_ANA_MST controller (0 or 1) and unmask target block in ANA_CONF1.
 * Strictly allowlists BBPLL (0x66), SAR_ADC (0x69) and the regulators (0x6D) only (fail-closed, zero RF TX).
 * Follows ESP-IDF v5.5.6 regi2c_impl.c / soc/i2c_ana_mst_reg.h. */
static int i2c_ana_select(u8 block, u32 *ctrl_reg_out)
{
    u32 conf2 = REG(C6_I2C_ANA_MST_BASE + 0x20u); /* I2C_ANA_MST_ANA_CONF2_REG */
    u32 mst_bit = 0u;
    u32 rd_mask = 0u;
    if (block == C6_I2C_BLK_BBPLL) {
        mst_bit = C6_BIT(9);
        rd_mask = (~C6_BIT(7)) & 0x00FFFFFFu;
    } else if (block == C6_I2C_BLK_SAR_ADC) {
        mst_bit = C6_BIT(11);
        rd_mask = (~C6_BIT(9)) & 0x00FFFFFFu;
    } else if (block == C6_I2C_BLK_REGULATORS) {
        mst_bit = C6_BIT(12);
        rd_mask = (~C6_BIT(10)) & 0x00FFFFFFu;
    } else {
        return 0;
    }
    REG(C6_I2C_ANA_MST_BASE + 0x1Cu) = rd_mask; /* I2C_ANA_MST_ANA_CONF1_REG */
    c6_fence();
    u32 idx = (conf2 & mst_bit) ? 0u : 1u;
    *ctrl_reg_out = C6_I2C_ANA_MST_BASE + 4u * idx; /* I2C0_CTRL (+0x00) or I2C1_CTRL (+0x04) */
    return 1;
}

static int i2c_ana_wait_idle(u32 ctrl_reg)
{
    u32 t0 = cycles();
    u32 lim = (u32)CPU_MHZ * 2000u;
    while (REG(ctrl_reg) & C6_BIT(25)) { /* I2C_ANA_MST_I2Cx_BUSY */
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    return 1;
}

u8 c6_i2c_ana_read(u8 block, u8 reg)
{
    u32 ctrl_reg = 0u;
    if (!i2c_ana_select(block, &ctrl_reg)) return 0u;
    if (!i2c_ana_wait_idle(ctrl_reg)) return 0u;
    REG(ctrl_reg) = ((u32)reg << 8) | (u32)block;
    c6_fence();
    if (!i2c_ana_wait_idle(ctrl_reg)) return 0u;
    return (u8)((REG(ctrl_reg) >> 16) & 0xFFu);
}

int c6_i2c_ana_write(u8 block, u8 reg, u8 val)
{
    u32 ctrl_reg = 0u;
    if (!i2c_ana_select(block, &ctrl_reg)) return 0;
    if (!i2c_ana_wait_idle(ctrl_reg)) return 0;
    REG(ctrl_reg) = C6_BIT(24) | ((u32)val << 16) | ((u32)reg << 8) | (u32)block;
    c6_fence();
    return i2c_ana_wait_idle(ctrl_reg);
}

int c6_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val)
{
    if (msb > 7u || lsb > msb) return 0;
    u8 cur = c6_i2c_ana_read(block, reg);
    u32 width = (u32)(msb - lsb + 1u);
    u32 field_mask = ((1u << width) - 1u) << lsb;
    u8 next = (u8)((cur & ~field_mask) | (((u32)val << lsb) & field_mask));
    return c6_i2c_ana_write(block, reg, next);
}

/* After power-up the core voltage has one value for all chips, but at 160 MHz some may need more. An ESP32-S3
 * without this setting stayed silent after power-up. The factory stores what each chip needs. As in ESP-IDF, the codes
 * get 2 more because of the clock change, and chips without stored values get 25 and 26.
 * The CPU must run from the crystal and the analog bus must be on. Not measured on an ESP32-C6.
 * Returns 1 << 16 if the regulators really follow these codes | low-power part << 8 | core. */
static u32 c6_core_voltage(void)
{
    const u32 version = REG(C6_EFUSE_MAC_SPI_SYS_3) >> 27; /* of the eFuse block: major [4:3], minor [2:0] */
    const u32 stored = version >= 3u ? REG(C6_EFUSE_MAC_SPI_SYS_2) : 0u;
    u32 core = stored & 31u, lp = stored >> 5 & 31u;
    core = !core ? 25u : core > 29u ? 31u : core + 2u;
    lp = !lp ? 26u : lp > 29u ? 31u : lp + 2u;
    REG(C6_PMU_LP_REGULATOR) = (REG(C6_PMU_LP_REGULATOR) & ~(31u << 27)) | lp << 27;
    REG(C6_PMU_CORE_REGULATOR) = (REG(C6_PMU_CORE_REGULATOR) & ~(31u << 27)) | core << 27 | C6_BIT(14); /* not automatic */
    c6_fence();
    /* Until now the regulators may have used codes of their own. Let them follow these two. */
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_REGULATORS, 5u, 7u, 7u, 1u);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_REGULATORS, 7u, 7u, 7u, 1u);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_REGULATORS, 13u, 3u, 2u, 0u);
    delay_us(40u);
    const u32 follow = c6_i2c_ana_read(C6_I2C_BLK_REGULATORS, 5u) & c6_i2c_ana_read(C6_I2C_BLK_REGULATORS, 7u) & 0x80u;
    return follow << 9 | REG(C6_PMU_LP_REGULATOR) >> 27 << 8 | REG(C6_PMU_CORE_REGULATOR) >> 27;
}

/* 0: the crystal, 1: the PLL. */
static void clock_source(u32 source)
{
    REG(C6_PCR_SYSCLK_CONF) = (REG(C6_PCR_SYSCLK_CONF) & ~(3u << 16)) | (source << 16);
    REG(C6_PMU_IMM_SLEEP_SYSCLK) = C6_BIT(31); /* clk_ll_cpu_clk_src_lock_release */
    c6_fence();
}

/* CPU, AHB and APB at 40 MHz. The crystal and the PLL have separate dividers, except for APB. */
static void clock_setup_crystal(void)
{
    REG(C6_PCR_AHB_FREQ_CONF) = (REG(C6_PCR_AHB_FREQ_CONF) & ~0xFFu) | 0u;
    REG(C6_PCR_CPU_FREQ_CONF) = (REG(C6_PCR_CPU_FREQ_CONF) & ~0xFFu) | 0u;
    REG(C6_PCR_APB_FREQ_CONF) = (REG(C6_PCR_APB_FREQ_CONF) & ~0xFFFFu) | 0u;
    clock_source(0u);
}

#if CPU_MHZ != 40
/* Sets the PLL to 480 MHz. It has had its power since c6_modem_i2c_mst_enable(). The CPU must run from the crystal, so the
 * waits here take four times as long as they say.
 * Returns 1 << 8 if the PLL is ready to use | its status register: bits 3:0 calibration result, 4 and 5 out of range.
 *
 * This works like the start-up of the ESP32-C5, which has the same PLL block and was measured on a board:
 *   - Bit 7 of the status is called lock, but it read 0 while the PLL ran at exactly 480 MHz. So it is not used here.
 *     ESP-IDF does not use it either: it waits for the calibration.
 *   - After power-up the settings were not the ones for 480 MHz, so they are always written.
 * Different on the ESP32-C6: the crystal has 40 MHz instead of 48, so the settings have other values.
 * On the first ESP32-C6 (revision 0.1, from RAM), the status was 0xc2, so bit 7 was 1 there, and the CPU ran at 160.00 MHz.
 * When this check had failed before, the log still came over USB. But that was the bus, not the PLL: if the PLL itself
 * fails, USB may stop too, because it takes its clock from there. */
static u32 start_pll(void)
{
    /* Calibrate with the settings for a 40 MHz crystal (clk_tree_ll.h:301-362, rtc_clk.c:160-178). */
    REG(C6_I2C_ANA_MST_CONF0) = (REG(C6_I2C_ANA_MST_CONF0) & ~C6_BIT(2)) | C6_BIT(3);
    c6_fence();
    (void)c6_i2c_ana_write(C6_I2C_BLK_BBPLL, 2u, 5u << 4);
    (void)c6_i2c_ana_write(C6_I2C_BLK_BBPLL, 3u, 8u);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_BBPLL, 5u, 2u, 0u, 0u);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_BBPLL, 5u, 6u, 4u, 0u);
    (void)c6_i2c_ana_write(C6_I2C_BLK_BBPLL, 6u, (1u << 6) | (3u << 4) | 3u);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_BBPLL, 9u, 1u, 0u, 2u);
    const u32 t0 = cycles();
    u32 done;
    while (!(done = REG(C6_I2C_ANA_MST_CONF0) & C6_BIT(24))) { /* I2C_MST_BBPLL_CAL_DONE */
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 1000u) break;
    }
    delay_us(20u);
    REG(C6_I2C_ANA_MST_CONF0) = (REG(C6_I2C_ANA_MST_CONF0) & ~C6_BIT(3)) | C6_BIT(2);
    c6_fence();

    /* Registers 2 and 3 set the frequency. A bus that hangs reads as 0, which fails here too. */
    const u32 status = c6_i2c_ana_read(C6_I2C_BLK_BBPLL, 8u);
    const u32 ready = done && !(status & 0x30u) && c6_i2c_ana_read(C6_I2C_BLK_BBPLL, 2u) == 5u << 4 &&
                      c6_i2c_ana_read(C6_I2C_BLK_BBPLL, 3u) == 8u;
    return ready << 8 | status;
}

/* The PLL's 480 MHz are divided by a fixed 3, then CPU / 1 = 160 MHz, AHB / 4 = 40 MHz and APB = AHB (clk_tree_ll.h:376).
 * The flash clock is set to 480 / 6 = 80 MHz first: the default of 120 MHz is too fast before flash timing is tuned
 * (rtc_clk_init.c). */
static void clock_setup_pll(void)
{
    REG(C6_PCR_MSPI_CLK_CONF) = (REG(C6_PCR_MSPI_CLK_CONF) & ~(0xFFu << 8)) | (5u << 8);
    REG(C6_PCR_CPU_FREQ_CONF) = (REG(C6_PCR_CPU_FREQ_CONF) & ~((0xFFu << 8) | C6_BIT(16))) | (0u << 8);
    REG(C6_PCR_AHB_FREQ_CONF) = (REG(C6_PCR_AHB_FREQ_CONF) & ~(0xFFu << 8)) | (3u << 8);
    REG(C6_PCR_APB_FREQ_CONF) = (REG(C6_PCR_APB_FREQ_CONF) & ~0xFFFFu) | 0u;
    c6_fence();
    clock_source(1u);
}
#endif

static u32 read_flash_jedec(void)
{
    /* SPIMEM1 (0x60003000) CS0 user command 0x9F (24-bit JEDEC ID), restoring all regs.
     * Anchor: soc/esp32c6/register/soc/spi_mem_reg.h & io_mux_reg.h:118-124. */
    const u32 spi = C6_SPIMEM1_BASE;
    u32 sv_misc = REG(spi + 0x34u);
    u32 sv_ctrl = REG(spi + 0x08u);
    u32 sv_clk  = REG(spi + 0x14u);
    u32 sv_user = REG(spi + 0x18u);
    u32 sv_cmd  = REG(spi + 0x20u);
    u32 sv_len  = REG(spi + 0x28u);
    u32 sv_w0   = REG(spi + 0x58u);

#if !HF
    /* On RAM boot, ensure MSPI flash pads GPIO24..30 (excluding GPIO27=VDD_SPI) use func 0. */
    static const u32 fpads[6] = { 24u, 25u, 26u, 28u, 29u, 30u };
    for (u32 i = 0u; i < 6u; ++i) {
        REG(C6_IO_MUX_PIN(fpads[i])) = (2u << 10) | C6_BIT(9) | C6_BIT(8);
    }
    c6_fence();
#endif

    REG(spi + 0x34u) = (sv_misc & ~C6_BIT(0)) | C6_BIT(1); /* CS0 active, CS1 disabled */
    REG(spi + 0x08u) = C6_BIT(21) | C6_BIT(19) | C6_BIT(18); /* WP_REG | D_POL | Q_POL */
    REG(spi + 0x14u) = 0x00070307u; /* conservative slow SPI clock */
    REG(spi + 0x18u) = C6_BIT(31) | C6_BIT(28); /* USR_COMMAND | USR_MISO */
    REG(spi + 0x20u) = (7u << 28) | 0x9Fu; /* 8-bit opcode 0x9F */
    REG(spi + 0x28u) = 23u; /* 24-bit MISO read */
    REG(spi + 0x58u) = 0u;
    c6_fence();

    REG(spi + 0x00u) = C6_BIT(18); /* SPI_MEM_USR */
    u32 t0 = cycles();
    int timed_out = 0;
    while (REG(spi + 0x00u) & C6_BIT(18)) {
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
    c6_fence();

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
    u32 bad    = disarm_watchdogs();
    u32 sys_in = REG(C6_PCR_SYSCLK_CONF);
    u32 cpu_in = REG(C6_PCR_CPU_FREQ_CONF);
    u32 ahb_in = REG(C6_PCR_AHB_FREQ_CONF);
    u32 rst    = REG(C6_LP_CLKRST_RESET_CAUSE) & 0x1Fu;

    clock_setup_crystal(); /* after a USB reset the CPU can still be running on the PLL */
    c6_modem_i2c_mst_enable();
    const u32 volts = c6_core_voltage();
#if CPU_MHZ == 40
    const u32 clock_ok = 1u; /* this build does not use the PLL */
#else
    const u32 pll = start_pll(), clock_ok = pll >> 8;
    if (clock_ok) clock_setup_pll();
#endif
    c6_systimer_init();
    serial_init();
    save_log();

    line("mode_flash", (u32)HF);
    line("chip_rev", c6_chip_rev());
    line("reset", rst);
    line("wdt_bad", bad);
    line("vcore", volts);
#if CPU_MHZ != 40
    line("pll_status", pll);
#endif
    line("sys_in", sys_in);
    line("cpu_in", cpu_in);
    line("ahb_in", ahb_in);
    line("sys", REG(C6_PCR_SYSCLK_CONF));
    line("cpu", REG(C6_PCR_CPU_FREQ_CONF));
    line("ahb", REG(C6_PCR_AHB_FREQ_CONF));
    line("xtal_reg_mhz", (REG(C6_PCR_SYSCLK_CONF) >> 24) & 0x7Fu);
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
