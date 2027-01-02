/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Register-level zero-SDK definitions and helpers for ESP32-C6 (RV32IMAC).
 *
 * Register bases, offsets, and bitfields follow the Espressif ESP32-C6 Technical Reference Manual
 * (TRM) and ESP-IDF v5.5.6 headers (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32c6/register/soc/{reg_base,pcr,pmu,lp_clkrst,lp_wdt,efuse,usb_serial_jtag,
 *     systimer,apb_saradc,interrupt_matrix,plic,spi_mem,extmem,gpio,io_mux,i2c_ana_mst}_reg.h
 *   - components/soc/esp32c6/include/modem/{reg_base,modem_syscon_reg,modem_lpcon_reg}.h
 *   - components/soc/esp32c6/include/soc/{soc_caps,ext_mem_defs,gpio_sig_map,regi2c_bbpll,regi2c_saradc}.h
 *   - components/hal/esp32c6/include/hal/{clk_tree_ll,lpwdt_ll,mmu_ll,regi2c_ctrl_ll}.h
 *
 * Evidence status: L2 (compile, disassembly, ROM-call, and image-format verified only), except for what the starter uses:
 * start-up, USB, temperature, system timer and timer interrupt. That has run on one ESP32-C6, revision 0.1, from RAM (L3).
 * Strictly zero RF TX: PMU_XPD_TXRF_I2C (BIT28) and all RF TX blocks are never written. */
#ifndef EBM_C6_H
#define EBM_C6_H

#if !defined(EBM_HOST)
#include "ebm.h"
#if !defined(EBM_TYPES_H)
typedef signed char        i8;
typedef unsigned short     u16;
typedef signed short       i16;
typedef signed int         i32;
typedef unsigned long long u64;
typedef signed long long   i64;
typedef unsigned int       uptr;
#endif
#else
#include <stdint.h>
typedef uint8_t   u8;
typedef int8_t    i8;
typedef uint16_t  u16;
typedef int16_t   i16;
typedef uint32_t  u32;
typedef int32_t   i32;
typedef uint64_t  u64;
typedef int64_t   i64;
typedef uintptr_t uptr;
#endif

#ifndef C6_BIT
#define C6_BIT(k) (1u << (k))
#endif

#ifndef CPU_MHZ
#define CPU_MHZ 160u
#endif
#ifndef XTAL_MHZ
#define XTAL_MHZ 40u
#endif
#ifndef HF
#define HF 0
#endif

/* ============================================================================
 * ESP32-C6 Peripheral Base Addresses
 * Anchor: ESP-IDF components/soc/esp32c6/register/soc/reg_base.h & modem/reg_base.h
 * ============================================================================ */
#define C6_PLIC_MX_BASE       0x20001000u /* DR_REG_PLIC_MX_BASE */

#define C6_SPIMEM0_BASE       0x60002000u /* DR_REG_SPI0_BASE (MSPI0 + Flash MMU) */
#define C6_SPIMEM1_BASE       0x60003000u /* DR_REG_SPI1_BASE (MSPI1 user cmds) */
#define C6_I2C0_BASE          0x60004000u /* DR_REG_I2C_EXT_BASE */
#define C6_LEDC_BASE          0x60007000u /* DR_REG_LEDC_BASE */
#define C6_TIMG0_BASE         0x60008000u /* DR_REG_TIMERGROUP0_BASE */
#define C6_TIMG1_BASE         0x60009000u /* DR_REG_TIMERGROUP1_BASE */
#define C6_SYSTIMER_BASE      0x6000A000u /* DR_REG_SYSTIMER_BASE */
#define C6_APB_SARADC_BASE    0x6000E000u /* DR_REG_APB_SARADC_BASE */
#define C6_USJ_BASE           0x6000F000u /* DR_REG_USB_SERIAL_JTAG_BASE */
#define C6_INTMTX_BASE        0x60010000u /* DR_REG_INTMTX_BASE */

#define C6_GDMA_BASE          0x60080000u /* DR_REG_GDMA_BASE */
#define C6_IO_MUX_BASE        0x60090000u /* DR_REG_IO_MUX_BASE */
#define C6_GPIO_BASE          0x60091000u /* DR_REG_GPIO_BASE */
#define C6_PCR_BASE           0x60096000u /* DR_REG_PCR_BASE */

#define C6_MODEM_SYSCON_BASE  0x600A9800u /* DR_REG_MODEM_SYSCON_BASE (modem/reg_base.h) */
#define C6_MODEM_LPCON_BASE   0x600AF000u /* DR_REG_MODEM_LPCON_BASE  (modem/reg_base.h) */
#define C6_I2C_ANA_MST_BASE   0x600AF800u /* DR_REG_I2C_ANA_MST_BASE  (modem/reg_base.h) */

#define C6_PMU_BASE           0x600B0000u /* DR_REG_PMU_BASE */
#define C6_LP_CLKRST_BASE     0x600B0400u /* DR_REG_LP_CLKRST_BASE */
#define C6_EFUSE_BASE         0x600B0800u /* DR_REG_EFUSE_BASE */
#define C6_LP_WDT_BASE        0x600B1C00u /* DR_REG_LP_WDT_BASE */

#define C6_EXTMEM_BASE        0x600C8000u /* DR_REG_EXTMEM_BASE (Unified L1 Cache) */

/* ============================================================================
 * PCR (Power, Clock, and Reset) Registers
 * Anchor: ESP-IDF components/soc/esp32c6/register/soc/pcr_reg.h
 * ============================================================================ */
#define C6_PCR_MSPI_CLK_CONF       (C6_PCR_BASE + 0x01Cu) /* flash clock: [7:0]=LS_DIV, [15:8]=HS_DIV(5=>div6=80MHz) */
#define C6_PCR_I2C_CONF            (C6_PCR_BASE + 0x020u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_I2C_SCLK_CONF       (C6_PCR_BASE + 0x024u) /* BIT22=EN, BIT20=SEL(0=XTAL) */
#define C6_PCR_LEDC_CONF           (C6_PCR_BASE + 0x034u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_LEDC_SCLK_CONF      (C6_PCR_BASE + 0x038u) /* BIT22=EN, [21:20]=SEL(3=XTAL) */
#define C6_PCR_TG0_CONF            (C6_PCR_BASE + 0x03Cu) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_TG0_TIMER_CLK_CONF  (C6_PCR_BASE + 0x040u) /* BIT22=EN, [21:20]=SEL(0=XTAL) */
#define C6_PCR_TG0_WDT_CLK_CONF    (C6_PCR_BASE + 0x044u) /* BIT22=EN, [21:20]=SEL(0=XTAL) */
#define C6_PCR_TG1_CONF            (C6_PCR_BASE + 0x048u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_TG1_TIMER_CLK_CONF  (C6_PCR_BASE + 0x04Cu) /* BIT22=EN, [21:20]=SEL(0=XTAL) */
#define C6_PCR_TG1_WDT_CLK_CONF    (C6_PCR_BASE + 0x050u) /* BIT22=EN, [21:20]=SEL(0=XTAL) */
#define C6_PCR_SYSTIMER_CONF       (C6_PCR_BASE + 0x054u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_SYSTIMER_FUNC_CLK   (C6_PCR_BASE + 0x058u) /* BIT22=EN, BIT20=SEL(0=XTAL) */
#define C6_PCR_SARADC_CONF         (C6_PCR_BASE + 0x080u) /* BIT0=CLK, BIT1=RST, BIT2=REG_CLK, BIT3=REG_RST */
#define C6_PCR_SARADC_CLKM_CONF    (C6_PCR_BASE + 0x084u) /* BIT22=EN, [21:20]=SEL, [19:12]=DIV_NUM */
#define C6_PCR_TSENS_CLK_CONF      (C6_PCR_BASE + 0x088u) /* BIT23=RST, BIT22=EN, BIT20=SEL(1=XTAL) */
#define C6_PCR_USB_DEVICE_CONF     (C6_PCR_BASE + 0x08Cu) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_INTMTX_CONF         (C6_PCR_BASE + 0x090u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_GDMA_CONF           (C6_PCR_BASE + 0x0BCu) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_MODEM_APB_CONF      (C6_PCR_BASE + 0x108u) /* BIT0=CLK_EN, BIT1=RST_EN */
#define C6_PCR_SYSCLK_CONF         (C6_PCR_BASE + 0x110u) /* [17:16]=SOC_CLK_SEL(0=XTAL,1=SPLL,2=FOSC), [30:24]=XTAL_MHZ */
#define C6_PCR_CPU_FREQ_CONF       (C6_PCR_BASE + 0x118u) /* [7:0]=LS_DIV, [15:8]=HS_DIV, BIT16=HS_120M_FORCE */
#define C6_PCR_AHB_FREQ_CONF       (C6_PCR_BASE + 0x11Cu) /* [7:0]=LS_DIV, [15:8]=HS_DIV(3=>div4=40MHz) */
#define C6_PCR_APB_FREQ_CONF       (C6_PCR_BASE + 0x120u) /* [7:0]=DECREASE_DIV, [15:8]=APB_DIV */
#define C6_PCR_PLL_DIV_CLK_EN      (C6_PCR_BASE + 0x128u) /* [6:0]=240M/160M/120M/80M/48M/40M/20M */

/* ============================================================================
 * PMU, LP_CLKRST, LP_WDT, and eFuse Registers
 * Anchors: soc/pmu_reg.h, soc/lp_clkrst_reg.h, soc/lp_wdt_reg.h, soc/efuse_reg.h
 * ============================================================================ */
#define C6_PMU_HP_ACT_ICG_MODEM    (C6_PMU_BASE + 0x00Cu) /* [31:30]=DIG_ICG_MODEM_CODE (2=active) */
#define C6_PMU_CORE_REGULATOR      (C6_PMU_BASE + 0x028u) /* [31:27]=voltage code, BIT14=not automatic */
#define C6_PMU_LP_REGULATOR        (C6_PMU_BASE + 0x09Cu) /* [31:27]=voltage code */
#define C6_PMU_IMM_HP_CK_POWER     (C6_PMU_BASE + 0x0CCu) /* BIT30=BBPLL, BIT29=BBPLL_I2C, BIT28=BB_I2C, BIT25=BBPLL_ICG */
#define C6_PMU_IMM_SLEEP_SYSCLK    (C6_PMU_BASE + 0x0D0u) /* BIT31=UPDATE_DIG_SYS_CLK_SEL, BIT28=UPDATE_DIG_ICG_SWITCH */
#define C6_PMU_IMM_MODEM_ICG       (C6_PMU_BASE + 0x0DCu) /* BIT31=UPDATE_DIG_ICG_MODEM_EN */
#define C6_PMU_RF_PWC              (C6_PMU_BASE + 0x154u) /* BIT26=PERIF_I2C_RSTB, BIT27=XPD_PERIF_I2C, BIT28=TXRF(FORBIDDEN) */

#define C6_PMU_PERIF_I2C_RSTB         C6_BIT(26)
#define C6_PMU_XPD_PERIF_I2C          C6_BIT(27)
#define C6_PMU_XPD_TXRF_I2C_FORBIDDEN C6_BIT(28) /* NEVER SET: RF TX strictly forbidden */

#define C6_LP_CLKRST_RESET_CAUSE   (C6_LP_CLKRST_BASE + 0x10u) /* [4:0]=RESET_CAUSE */

#define C6_LP_WDT_CONFIG0          (C6_LP_WDT_BASE + 0x00u) /* BIT31=WDT_EN, BIT12=FLASHBOOT_MOD_EN */
#define C6_LP_WDT_WPROTECT         (C6_LP_WDT_BASE + 0x18u)
#define C6_LP_WDT_SWD_CONFIG       (C6_LP_WDT_BASE + 0x1Cu) /* BIT30=SWD_DISABLE, BIT18=AUTO_FEED_EN, BIT31=SWD_FEED */
#define C6_LP_WDT_SWD_WPROTECT     (C6_LP_WDT_BASE + 0x20u)
#define C6_WDT_WKEY                0x50D83AA1u /* LP_WDT_WKEY_VALUE & LP_WDT_SWD_WKEY_VALUE (lpwdt_ll.h) */

#define C6_EFUSE_MAC_SPI_SYS_2     (C6_EFUSE_BASE + 0x4Cu) /* [9:5]=voltage code for the low-power part, [4:0]=for the core */
#define C6_EFUSE_MAC_SPI_SYS_3     (C6_EFUSE_BASE + 0x50u) /* [31:27]=block version, [23:22]=MAJOR, [21:18]=MINOR */
#define C6_EFUSE_SYS_PART1_DATA4   (C6_EFUSE_BASE + 0x6Cu) /* [8:0]=TEMP_CALIB (BIT8=sign, [7:0]=0.1 C) */
#define C6_EFUSE_SYS_PART1_DATA5   (C6_EFUSE_BASE + 0x70u) /* [24:15]=ADC start value less 1600 */

/* ============================================================================
 * USB-Serial/JTAG, SYSTIMER, INTMTX, PLIC_MX
 * Anchors: soc/usb_serial_jtag_reg.h, soc/systimer_reg.h, soc/interrupt_matrix_reg.h, soc/plic_reg.h
 * ============================================================================ */
#define C6_USJ_EP1                 (C6_USJ_BASE + 0x00u)
#define C6_USJ_EP1_CONF            (C6_USJ_BASE + 0x04u) /* BIT0=WR_DONE, BIT1=IN_FREE, BIT2=OUT_AVAIL */
#define C6_USJ_INT_RAW             (C6_USJ_BASE + 0x08u) /* BIT3=SERIAL_IN_EMPTY_INT_RAW */
#define C6_USJ_INT_CLR             (C6_USJ_BASE + 0x14u)
#define C6_USJ_FRAM_NUM            (C6_USJ_BASE + 0x24u) /* [10:0]=SOF_FRAME_INDEX */
#define C6_USJ_IN_EP1_ST           (C6_USJ_BASE + 0x2Cu) /* [1:0]=state, 1 when idle */

#define C6_SYSTIMER_CONF           (C6_SYSTIMER_BASE + 0x00u) /* BIT31=CLK_EN, BIT30=UNIT0_WORK_EN, BIT28:27=UNIT0_STALL */
#define C6_SYSTIMER_UNIT0_OP       (C6_SYSTIMER_BASE + 0x04u) /* BIT30=UPDATE, BIT29=VALUE_VALID */
#define C6_SYSTIMER_UNIT0_HI       (C6_SYSTIMER_BASE + 0x40u) /* [19:0] */
#define C6_SYSTIMER_UNIT0_LO       (C6_SYSTIMER_BASE + 0x44u) /* [31:0] */

#define C6_INTMTX_TG0_T0_MAP       (C6_INTMTX_BASE + 0xCCu) /* [4:0]=CPU intr num */
#define C6_PLIC_MXINT_ENABLE       (C6_PLIC_MX_BASE + 0x00u)
#define C6_PLIC_MXINT_TYPE         (C6_PLIC_MX_BASE + 0x04u) /* 0=level, 1=edge */
#define C6_PLIC_MXINT_PRI(n)       (C6_PLIC_MX_BASE + 0x10u + 4u * (n))
#define C6_PLIC_MXINT_THRESH       (C6_PLIC_MX_BASE + 0x90u)

/* ============================================================================
 * Flash MMU (SPIMEM0) and Unified L1 Cache (EXTMEM)
 * Anchors: soc/spi_mem_reg.h, soc/extmem_reg.h, soc/ext_mem_defs.h, hal/mmu_ll.h
 * ============================================================================ */
#define C6_MMU_ITEM_CONTENT        (C6_SPIMEM0_BASE + 0x37Cu) /* BIT9=SOC_MMU_VALID, [8:0]=paddr page */
#define C6_MMU_ITEM_INDEX          (C6_SPIMEM0_BASE + 0x380u)
#define C6_MMU_POWER_CTRL          (C6_SPIMEM0_BASE + 0x384u) /* [4:3]=PAGE_SIZE(0=64KiB), BIT2=FORCE_PU */
#define C6_MMU_VALID_BIT           C6_BIT(9)                  /* SOC_MMU_VALID (ext_mem_defs.h:43) */

#define C6_CACHE_CTRL              (C6_EXTMEM_BASE + 0x04u) /* BIT0=SHUT_IBUS, BIT1=SHUT_DBUS */
#define C6_CACHE_SYNC_CTRL         (C6_EXTMEM_BASE + 0x98u) /* BIT0=INVALIDATE_ENA, BIT4=SYNC_DONE */
#define C6_CACHE_SYNC_MAP          (C6_EXTMEM_BASE + 0x9Cu) /* [5:0]=SYNC_MAP */
#define C6_CACHE_SYNC_ADDR         (C6_EXTMEM_BASE + 0xA0u) /* [31:0]=SYNC_ADDR */
#define C6_CACHE_SYNC_SIZE         (C6_EXTMEM_BASE + 0xA4u) /* [23:0]=SYNC_SIZE */

/* ============================================================================
 * Internal Analog I2C Blocks (Strictly BBPLL, SAR/TSENS and voltage regulators only; zero RF TX)
 * Anchors: ESP-IDF v5.5.6 soc/regi2c_bbpll.h, soc/regi2c_saradc.h, hal/regi2c_ctrl_ll.h, regi2c_impl.c
 * ============================================================================ */
#define C6_I2C_ANA_MST_CONF0       (C6_I2C_ANA_MST_BASE + 0x18u) /* PLL calibration: BIT2=stop, BIT3=start, BIT24=done */
#define C6_I2C_BLK_BBPLL           0x66u
#define C6_I2C_BLK_SAR_ADC         0x69u
#define C6_I2C_BLK_REGULATORS      0x6Du

/* ============================================================================
 * GPIO & IO_MUX Registers
 * Anchors: soc/gpio_reg.h, soc/io_mux_reg.h, soc/gpio_sig_map.h, soc/soc_caps.h
 * ============================================================================ */
#define C6_GPIO_MAX                30u    /* SOC_GPIO_PIN_COUNT = 31 (GPIO0..GPIO30) */
#define C6_GPIO_OUT_W1TS           (C6_GPIO_BASE + 0x008u)
#define C6_GPIO_OUT_W1TC           (C6_GPIO_BASE + 0x00Cu)
#define C6_GPIO_ENABLE_W1TS        (C6_GPIO_BASE + 0x024u)
#define C6_GPIO_ENABLE_W1TC        (C6_GPIO_BASE + 0x028u)
#define C6_GPIO_IN                 (C6_GPIO_BASE + 0x03Cu)
#define C6_GPIO_PIN(n)             (C6_GPIO_BASE + 0x074u + 4u * (n))
#define C6_GPIO_FUNC_IN_SEL(sig)   (C6_GPIO_BASE + 0x154u + 4u * (sig)) /* BIT7=SIG_IN_SEL */
#define C6_GPIO_FUNC_OUT_SEL(pin)  (C6_GPIO_BASE + 0x554u + 4u * (pin)) /* BIT9=OEN_SEL */
#define C6_IO_MUX_PIN(pin)         (C6_IO_MUX_BASE + 0x04u + 4u * (pin))
#define C6_IOMUX_GPIO_FN           (1u << 12) /* PIN_FUNC_GPIO = 1 */
#define C6_GPIO_SIMPLE_OUT_SIG     128u       /* SIG_GPIO_OUT_IDX = 128 */
#define C6_GPIO_OEN_SEL            C6_BIT(9)  /* GPIO_FUNC0_OEN_SEL = BIT(9) */
#define C6_GPIO_IN_SEL_EN          C6_BIT(7)  /* GPIO_SIG0_IN_SEL = BIT(7) */
#define C6_GPIO_SIG_LEDC_CH0       0u         /* LEDC_LS_SIG_OUT0_IDX = 0 */
#define C6_GPIO_SIG_I2C0_SCL       45u        /* I2CEXT0_SCL_{IN,OUT}_IDX = 45 */
#define C6_GPIO_SIG_I2C0_SDA       46u        /* I2CEXT0_SDA_{IN,OUT}_IDX = 46 */

/* Thermal safety ceiling (DAC=15, offset=0: T(C) = 0.4386*raw - 20.52).
 * raw=32 (~-6.5 C), raw=195 (~65.0 C, margin below 68 C ceiling). */
#define C6_TSENS_RAW_MIN           32u
#define C6_TSENS_RAW_MAX           195u

/* Pure C helpers (host-testable) */
int c6_mcp_pin_allowed(u32 pin, int want_output);
int c6_mcp_adc_channel_pin(u32 ch);
i32 c6_tsens_raw_to_c_x100(u32 raw);

#if !defined(EBM_HOST)
static inline void c6_fence(void)
{
    __asm__ volatile("fence iorw, iorw" ::: "memory");
}

static inline void c6_gpio_pad_cfg(u32 pin, int input_en, int pull_up, int pull_down, u32 drive)
{
    if (pin > C6_GPIO_MAX) return;
    u32 v = C6_IOMUX_GPIO_FN | ((drive & 3u) << 10);
    if (input_en)  v |= C6_BIT(9);
    if (pull_up)   v |= C6_BIT(8);
    if (pull_down) v |= C6_BIT(7);
    REG(C6_IO_MUX_PIN(pin)) = v;
}

static inline void c6_gpio_set_open_drain(u32 pin, int od)
{
    if (pin > C6_GPIO_MAX) return;
    if (od) REG(C6_GPIO_PIN(pin)) |= C6_BIT(2);
    else    REG(C6_GPIO_PIN(pin)) &= ~C6_BIT(2);
}

static inline void c6_gpio_out_enable(u32 pin, int en)
{
    if (pin > C6_GPIO_MAX) return;
    REG(en ? C6_GPIO_ENABLE_W1TS : C6_GPIO_ENABLE_W1TC) = C6_BIT(pin);
}

static inline void c6_gpio_write(u32 pin, int level)
{
    if (pin > C6_GPIO_MAX) return;
    REG(level ? C6_GPIO_OUT_W1TS : C6_GPIO_OUT_W1TC) = C6_BIT(pin);
}

static inline int c6_gpio_read(u32 pin)
{
    if (pin > C6_GPIO_MAX) return 0;
    return (int)((REG(C6_GPIO_IN) >> pin) & 1u);
}

static inline void c6_gpio_route_out(u32 pin, u32 sig, int force_oen)
{
    if (pin > C6_GPIO_MAX) return;
    u32 v = sig & 0xFFu;
    if (force_oen) v |= C6_GPIO_OEN_SEL;
    REG(C6_GPIO_FUNC_OUT_SEL(pin)) = v;
}

static inline void c6_gpio_route_in(u32 sig, u32 pin)
{
    if (pin > C6_GPIO_MAX) return;
    REG(C6_GPIO_FUNC_IN_SEL(sig)) = C6_GPIO_IN_SEL_EN | (pin & 0x3Fu);
}

/* Boot, analog I2C, SYSTIMER, TSENS, and serial extensions */
u32  c6_chip_rev(void);
void c6_modem_i2c_mst_enable(void);
u8   c6_i2c_ana_read(u8 block, u8 reg);
int  c6_i2c_ana_write(u8 block, u8 reg, u8 val);
int  c6_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val);
void c6_systimer_init(void);
u32  c6_uptime_us(void);
u32  c6_tsens_read_raw(void);
i32  c6_tsens_efuse_delta_x10(void);
u32 c6_adc_start_value(void);
i32  c6_tsens_cal_c_x100(u32 raw);
int  c6_serial_getc_nb(u8 *out);
void c6_wait_usb_host_attach(void);
void last_log(void);
#endif /* !EBM_HOST */

#endif
