/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Register-level zero-SDK definitions and helpers for ESP32-P4 (RV32IMAFC).
 *
 * Register bases, offsets, and bitfields follow the Espressif ESP32-P4 Technical Reference Manual
 * (TRM) and public ESP-IDF headers (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32p4/register/hw_ver3/soc/{reg_base,hp_sys_clkrst,lp_clkrst,lp_system,
 *     lpperi,lp_i2c_ana_mst,pmu,lp_wdt,timer_group,efuse,usb_serial_jtag,systimer,tsens,adc,
 *     lp_adc,ahb_dma,interrupt_core0,spi_mem_c,spi1_mem_c,cache,gpio,io_mux,ledc,i2c}_reg.h
 *   - components/soc/esp32p4/include/soc/{soc,soc_caps,ext_mem_defs,clic_reg,interrupt_reg,
 *     adc_channel,gpio_sig_map,regi2c_cpll,regi2c_dig_reg,regi2c_bias,regi2c_saradc}.h
 *   - components/esp_hal_clock/esp32p4/include/hal/clk_tree_ll.h
 *   - components/esp_hal_regi2c/esp32p4/{include/hal/regi2c_ctrl_ll.h,regi2c_impl.c}
 *   - components/esp_hal_wdt/esp32p4/include/hal/lpwdt_ll.h
 *   - components/hal/esp32p4/include/hal/{mmu_ll,cache_ll,efuse_ll,sar_ctrl_ll}.h
 *   - components/hal/include/hal/interrupt_clic_ll.h
 *   - components/esp_rom/patches/esp_rom_cache_writeback_esp32p4.c
 *
 * Evidence status: L2 (compile, disassembly, ROM-call, and image-format verified only;
 * not yet executed on physical ESP32-P4 silicon). */
#ifndef EBM_P4_H
#define EBM_P4_H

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

#ifndef P4_BIT
#define P4_BIT(k) (1u << (k))
#endif

#ifndef CPU_MHZ
#define CPU_MHZ 360u
#endif
#ifndef XTAL_MHZ
#define XTAL_MHZ 40u
#endif
#ifndef HF
#define HF 0
#endif

/* ============================================================================
 * ESP32-P4 Peripheral Base Addresses
 * Anchor: components/soc/esp32p4/register/hw_ver3/soc/reg_base.h & soc/clic_reg.h
 * ============================================================================ */
#define P4_CLIC_BASE          0x20800000u /* DR_REG_CLIC_BASE */
#define P4_CLIC_CTRL_BASE     0x20801000u /* DR_REG_CLIC_CTRL_BASE */
#define P4_CACHE_BASE         0x3FF10000u /* DR_REG_CACHE_BASE (L1 + L2 Cache) */

#define P4_AHB_DMA_BASE       0x50085000u /* DR_REG_AHB_DMA_BASE (AHB-GDMA v2) */
#define P4_SPIMEM0_BASE       0x5008C000u /* DR_REG_FLASH_SPI0_BASE (MSPI0 + Flash MMU) */
#define P4_SPIMEM1_BASE       0x5008D000u /* DR_REG_FLASH_SPI1_BASE (MSPI1 user cmds) */

#define P4_TIMG0_BASE         0x500C2000u /* DR_REG_TIMG0_BASE */
#define P4_TIMG1_BASE         0x500C3000u /* DR_REG_TIMG1_BASE */
#define P4_I2C0_BASE          0x500C4000u /* DR_REG_I2C0_BASE */
#define P4_USJ_BASE           0x500D2000u /* DR_REG_USB_SERIAL_JTAG_BASE */
#define P4_LEDC_BASE          0x500D3000u /* DR_REG_LEDC_BASE */
#define P4_INTMTX0_BASE       0x500D6000u /* DR_REG_INTERRUPT_CORE0_BASE */
#define P4_ADC_BASE           0x500DE000u /* DR_REG_ADC_BASE (HP DIG SAR ADC) */
#define P4_GPIO_BASE          0x500E0000u /* DR_REG_GPIO_BASE */
#define P4_IO_MUX_BASE        0x500E1000u /* DR_REG_IO_MUX_BASE */
#define P4_SYSTIMER_BASE      0x500E2000u /* DR_REG_SYSTIMER_BASE */
#define P4_HP_CLKRST_BASE     0x500E6000u /* DR_REG_HP_SYS_CLKRST_BASE */

#define P4_LP_SYS_BASE        0x50110000u /* DR_REG_LP_SYS_BASE */
#define P4_LP_CLKRST_BASE     0x50111000u /* DR_REG_LP_CLKRST_BASE */
#define P4_PMU_BASE           0x50115000u /* DR_REG_PMU_BASE */
#define P4_LP_WDT_BASE        0x50116000u /* DR_REG_LP_WDT_BASE */

#define P4_LPPERI_BASE        0x50120000u /* DR_REG_LPPERI_BASE */
#define P4_I2C_ANA_MST_BASE   0x50124000u /* DR_REG_LP_I2C_ANA_MST_BASE */
#define P4_LP_ADC_BASE        0x50127000u /* DR_REG_LP_ADC_BASE (RTC/LP SAR ADC) */
#define P4_EFUSE_BASE         0x5012D000u /* DR_REG_EFUSE_BASE */
#define P4_TSENS_BASE         0x5012F000u /* DR_REG_LP_TSENSOR_BASE */

/* ============================================================================
 * HP_SYS_CLKRST, LP_CLKRST, and LPPERI Clock/Reset Registers
 * Anchors: soc/hp_sys_clkrst_reg.h, soc/lp_clkrst_reg.h, soc/lpperi_reg.h
 * ============================================================================ */
#define P4_HP_ROOT_CLK_CTRL0  (P4_HP_CLKRST_BASE + 0x04u) /* BIT4=UPDATE, [12:5]=CPU_DIV, [20:13]=NUM, [28:21]=DEN */
#define P4_HP_ROOT_CLK_CTRL1  (P4_HP_CLKRST_BASE + 0x08u) /* [7:0]=MEM_DIV, [31:24]=SYS_DIV */
#define P4_HP_ROOT_CLK_CTRL2  (P4_HP_CLKRST_BASE + 0x0Cu) /* [23:16]=APB_DIV */
#define P4_HP_SOC_CLK_CTRL0   (P4_HP_CLKRST_BASE + 0x14u) /* BIT30=FLASH_SYS_CLK_EN */
#define P4_HP_SOC_CLK_CTRL1   (P4_HP_CLKRST_BASE + 0x18u) /* BIT3=AHB_PDMA_SYS_CLK_EN */
#define P4_HP_SOC_CLK_CTRL2   (P4_HP_CLKRST_BASE + 0x1Cu) /* BIT4=INTRMTX, BIT5=ADC, BIT12=I2C0, BIT21=TG0, BIT22=TG1, BIT23=SYSTIMER, BIT29=USB_DEV */
#define P4_HP_SOC_CLK_CTRL3   (P4_HP_CLKRST_BASE + 0x20u) /* BIT0=LEDC_APB_CLK_EN */
#define P4_HP_PERI_CLK_CTRL10 (P4_HP_CLKRST_BASE + 0x40u) /* BIT0=I2C0_SEL(0=XTAL), BIT1=I2C0_EN, [9:2]=I2C0_DIV */
#define P4_HP_PERI_CLK_CTRL20 (P4_HP_CLKRST_BASE + 0x94u) /* [23:22]=TG0_T0_SEL, BIT24=TG0_T0_EN, [29:28]=TG0_WDT_SEL, BIT30=TG0_WDT_EN */
#define P4_HP_PERI_CLK_CTRL21 (P4_HP_CLKRST_BASE + 0x98u) /* [27:26]=TG1_WDT_SEL, BIT28=TG1_WDT_EN, BIT29=SYSTIMER_SEL(0=XTAL), BIT30=SYSTIMER_EN */
#define P4_HP_PERI_CLK_CTRL22 (P4_HP_CLKRST_BASE + 0x9Cu) /* [1:0]=LEDC_SEL(0=XTAL), BIT2=LEDC_EN, [31:30]=ADC_SEL(0=XTAL,2=PLL80M) */
#define P4_HP_PERI_CLK_CTRL23 (P4_HP_CLKRST_BASE + 0xA0u) /* BIT0=ADC_CLK_EN, [8:1]=ADC_DIV_NUM, [16:9]=NUM, [24:17]=DEN */
#define P4_HP_ANA_PLL_CTRL0   (P4_HP_CLKRST_BASE + 0xBCu) /* BIT2=CPU_PLL_CAL_END, BIT3=CPU_PLL_CAL_STOP */
#define P4_HP_RST_EN1         (P4_HP_CLKRST_BASE + 0xC4u) /* BIT1=AHB_PDMA, BIT5=STIMER, BIT6=TG0, BIT7=TG1, BIT22=I2C0, BIT29=LEDC */
#define P4_HP_RST_EN2         (P4_HP_CLKRST_BASE + 0xC8u) /* BIT0=INTRMTX, BIT10=ADC */

#define P4_LP_SYS_CTRL        (P4_LP_SYS_BASE + 0x08u)    /* [28:21]=LP_FIB_SEL */
#define P4_LP_CLK_EN          (P4_LP_CLKRST_BASE + 0x08u) /* BIT29=PLL8M_CLK_FORCE_ON */
#define P4_LP_RESET_CAUSE     (P4_LP_CLKRST_BASE + 0x10u) /* [12:7]=HPCORE0_RESET_CAUSE */
#define P4_LP_HP_CLK_CTRL     (P4_LP_CLKRST_BASE + 0x40u) /* [1:0]=HP_ROOT_CLK_SRC_SEL(0=XTAL,1=CPLL,2=FOSC), BIT2=EN, BIT26=CPLL_EN */
#define P4_LP_USB_CLKRST0     (P4_LP_CLKRST_BASE + 0x44u) /* BIT5=USB_DEVICE_48M_CLK_EN */
#define P4_LP_USB_CLKRST1     (P4_LP_CLKRST_BASE + 0x48u) /* BIT4=RST_EN_USB_DEVICE */

#define P4_LPPERI_CLK_EN      (P4_LPPERI_BASE + 0x00u)    /* BIT17=LP_TSENS, BIT23=LP_ADC, BIT27=LP_I2CMST */
#define P4_LPPERI_RESET_EN    (P4_LPPERI_BASE + 0x08u)    /* BIT18=LP_TSENS, BIT24=LP_ADC, BIT26=LP_I2CMST */

/* ============================================================================
 * PMU, LP_WDT, eFuse, and Analog I2C Master
 * Anchors: soc/{pmu,lp_wdt,efuse,lp_i2c_ana_mst}_reg.h, regi2c_impl.c
 * ============================================================================ */
#define P4_PMU_HP_ACT_BIAS         (P4_PMU_BASE + 0x018u) /* [22:18]=HP_ACTIVE_DCM_VSET */
#define P4_PMU_HP_ACT_REGULATOR0   (P4_PMU_BASE + 0x028u) /* [31:27]=DBIAS, BIT18=XPD, BIT14=DBIAS_SEL, [13:9]=HP_DBIAS_VOL */
#define P4_PMU_HP_SLP_LP_REG0      (P4_PMU_BASE + 0x09Cu) /* [31:27]=LP_REGULATOR_DBIAS */
#define P4_PMU_HP_SLP_LP_CK_PWR    (P4_PMU_BASE + 0x0ACu) /* BIT27=XPD_LPPLL */
#define P4_PMU_IMM_HP_CK_POWER     (P4_PMU_BASE + 0x0CCu) /* BIT27=XPD_CPLL, BIT23=XPD_CPLL_I2C, BIT17=GLOBAL_CPLL_ICG */
#define P4_PMU_PWR_DCDC_SWITCH     (P4_PMU_BASE + 0x10Cu) /* BIT0=FORCE_PU, BIT1=FORCE_PD */
#define P4_PMU_RF_PWC              (P4_PMU_BASE + 0x15Cu) /* BIT26=PERIF_I2C_RSTB, BIT27=XPD_PERIF_I2C, BIT28=TXRF(FORBIDDEN) */
#define P4_PMU_DCM_CTRL            (P4_PMU_BASE + 0x204u) /* BIT0=DCDC_ON_REQ, BIT7=DCDC_DONE_FORCE, BIT11=DCDC_FB_RES_FORCE_PD */

#define P4_PMU_PERIF_I2C_RSTB         P4_BIT(26)
#define P4_PMU_XPD_PERIF_I2C          P4_BIT(27)
#define P4_PMU_XPD_TXRF_I2C_FORBIDDEN P4_BIT(28)

#define P4_LP_WDT_CONFIG0          (P4_LP_WDT_BASE + 0x00u) /* BIT31=WDT_EN, BIT12=FLASHBOOT_MOD_EN */
#define P4_LP_WDT_WPROTECT         (P4_LP_WDT_BASE + 0x18u)
#define P4_LP_WDT_SWD_CONFIG       (P4_LP_WDT_BASE + 0x1Cu) /* BIT30=SWD_DISABLE, BIT18=AUTO_FEED_EN, BIT31=SWD_FEED */
#define P4_LP_WDT_SWD_WPROTECT     (P4_LP_WDT_BASE + 0x20u)
#define P4_WDT_WKEY                0x50D83AA1u /* LP_WDT_WKEY_VALUE & LP_WDT_SWD_WKEY_VALUE (lpwdt_ll.h:25-27) */

#define P4_EFUSE_MAC_SYS_2         (P4_EFUSE_BASE + 0x04Cu) /* BIT23=MAJOR_HI, [5:4]=MAJOR_LO, [3:0]=MINOR, [10:8]=BLK_VER_MIN */
#define P4_EFUSE_MAC_SYS_4         (P4_EFUSE_BASE + 0x054u) /* [19:16]=ACTIVE_HP_DBIAS, [23:20]=ACTIVE_LP_DBIAS */
#define P4_EFUSE_SYS_PART1_DATA4   (P4_EFUSE_BASE + 0x06Cu) /* [31:30] and DATA5 [7:0]=ADC1 start value less 1400 */
#define P4_EFUSE_SYS_PART1_DATA5   (P4_EFUSE_BASE + 0x070u)
#define P4_EFUSE_SYS_PART2_DATA3   (P4_EFUSE_BASE + 0x168u) /* [9:0]=TEMPERATURE_SENSOR (BIT8=sign, [7:0]=0.1 C) */

#define P4_I2C_ANA_I2C0_CTRL       (P4_I2C_ANA_MST_BASE + 0x00u) /* BIT25=BUSY, BIT24=WR, [23:16]=DATA, [15:8]=ADDR, [7:0]=SLAVE */
#define P4_I2C_ANA_CONF1           (P4_I2C_ANA_MST_BASE + 0x1Cu)
#define P4_I2C_ANA_CONF2           (P4_I2C_ANA_MST_BASE + 0x20u)
#define P4_I2C_ANA_CLK160M         (P4_I2C_ANA_MST_BASE + 0x34u) /* BIT0=CLK_I2C_MST_SEL_160M */

/* Internal analog I2C blocks (regi2c_impl.c:58-81) */
#define P4_I2C_BLK_CPLL            0x67u
#define P4_I2C_BLK_SAR_ADC         0x69u
#define P4_I2C_BLK_BIAS            0x6Au
#define P4_I2C_BLK_DIG_REG         0x6Du

/* ============================================================================
 * USB-Serial/JTAG, SYSTIMER, INTMTX, and CLIC
 * Anchors: soc/{usb_serial_jtag,systimer,interrupt_core0}_reg.h, soc/clic_reg.h
 * ============================================================================ */
#define P4_USJ_EP1                 (P4_USJ_BASE + 0x00u)
#define P4_USJ_EP1_CONF            (P4_USJ_BASE + 0x04u) /* BIT0=WR_DONE, BIT1=IN_FREE, BIT2=OUT_AVAIL */
#define P4_USJ_INT_RAW             (P4_USJ_BASE + 0x08u) /* BIT3=SERIAL_IN_EMPTY_INT_RAW */
#define P4_USJ_INT_CLR             (P4_USJ_BASE + 0x14u)
#define P4_USJ_FRAM_NUM            (P4_USJ_BASE + 0x24u) /* [10:0]=SOF_FRAME_INDEX */
#define P4_USJ_IN_EP1_ST           (P4_USJ_BASE + 0x2Cu) /* [1:0]=state, 1 when idle */

#define P4_SYSTIMER_CONF           (P4_SYSTIMER_BASE + 0x00u) /* BIT31=CLK_EN, BIT30=UNIT0_WORK_EN, BIT28:27=UNIT0_STALL */
#define P4_SYSTIMER_UNIT0_OP       (P4_SYSTIMER_BASE + 0x04u) /* BIT30=UPDATE, BIT29=VALUE_VALID */
#define P4_SYSTIMER_UNIT0_HI       (P4_SYSTIMER_BASE + 0x40u) /* [19:0] */
#define P4_SYSTIMER_UNIT0_LO       (P4_SYSTIMER_BASE + 0x44u) /* [31:0] */

#define P4_INTMTX_TG0_T0_MAP       (P4_INTMTX0_BASE + 0xB8u)  /* INTERRUPT_CORE0_TIMERGRP0_T0_INT_MAP_REG */
#define P4_CLIC_EXT_OFFSET         16u                        /* CLIC_EXT_INTR_NUM_OFFSET */
#define P4_CLIC_INT_CONFIG         (P4_CLIC_BASE + 0x00u)
#define P4_CLIC_INT_THRESH         (P4_CLIC_BASE + 0x08u)     /* rev < 3 MMIO threshold [31:24] */
#define P4_CLIC_INT_CTRL(i)        (P4_CLIC_CTRL_BASE + 4u * (i)) /* [31:24]=CTL, [18:17]=TRIG, BIT16=SHV, BIT8=IE, BIT0=IP */

/* ============================================================================
 * Flash MMU (SPIMEM0) and L1/L2 Cache (CACHE)
 * Anchors: soc/spi_mem_c_reg.h, soc/cache_reg.h, soc/ext_mem_defs.h, hal/mmu_ll.h
 * ============================================================================ */
#define P4_MMU_ITEM_CONTENT        (P4_SPIMEM0_BASE + 0x37Cu) /* BIT12=SOC_MMU_FLASH_VALID, [10:0]=paddr page */
#define P4_MMU_ITEM_INDEX          (P4_SPIMEM0_BASE + 0x380u)
#define P4_MMU_POWER_CTRL          (P4_SPIMEM0_BASE + 0x384u) /* [4:3]=PAGE_SIZE(0=64KiB), BIT2=FORCE_PU */
#define P4_MMU_FLASH_VALID_BIT     P4_BIT(12)                 /* SOC_MMU_FLASH_VALID (ext_mem_defs.h:57) */

#define P4_CACHE_L1_ICACHE_CTRL    (P4_CACHE_BASE + 0x00u) /* BIT0=SHUT_IBUS0 */
#define P4_CACHE_L1_DCACHE_CTRL    (P4_CACHE_BASE + 0x04u) /* BIT0=SHUT_DBUS0 */
#define P4_CACHE_SYNC_CTRL         (P4_CACHE_BASE + 0x98u) /* BIT0=INV, BIT2=WB, BIT3=WB_INV, BIT4=SYNC_DONE */
#define P4_CACHE_SYNC_MAP          (P4_CACHE_BASE + 0x9Cu) /* [5:0]=L1-I0..3, L1-D, L2 */
#define P4_CACHE_SYNC_ADDR         (P4_CACHE_BASE + 0xA0u) /* [31:0]=SYNC_ADDR */
#define P4_CACHE_SYNC_SIZE         (P4_CACHE_BASE + 0xA4u) /* [27:0]=SYNC_SIZE */

/* ============================================================================
 * GPIO & IO_MUX Registers (55 pins: GPIO0..GPIO54, bank 0 = 0..31, bank 1 = 32..54)
 * Anchors: soc/gpio_reg.h, soc/io_mux_reg.h, soc/gpio_sig_map.h, soc/soc_caps.h
 * ============================================================================ */
#define P4_GPIO_MAX                54u    /* SOC_GPIO_PIN_COUNT = 55 (GPIO0..GPIO54) */
#define P4_GPIO_OUT_W1TS           (P4_GPIO_BASE + 0x008u)
#define P4_GPIO_OUT_W1TC           (P4_GPIO_BASE + 0x00Cu)
#define P4_GPIO_OUT1_W1TS          (P4_GPIO_BASE + 0x014u)
#define P4_GPIO_OUT1_W1TC          (P4_GPIO_BASE + 0x018u)
#define P4_GPIO_ENABLE_W1TS        (P4_GPIO_BASE + 0x024u)
#define P4_GPIO_ENABLE_W1TC        (P4_GPIO_BASE + 0x028u)
#define P4_GPIO_ENABLE1_W1TS       (P4_GPIO_BASE + 0x030u)
#define P4_GPIO_ENABLE1_W1TC       (P4_GPIO_BASE + 0x034u)
#define P4_GPIO_IN                 (P4_GPIO_BASE + 0x03Cu)
#define P4_GPIO_IN1                (P4_GPIO_BASE + 0x040u)
#define P4_GPIO_PIN(n)             (P4_GPIO_BASE + 0x074u + 4u * (n))
#define P4_GPIO_FUNC_IN_SEL(sig)   (P4_GPIO_BASE + 0x158u + 4u * (sig)) /* BIT7=SIG_IN_SEL */
#define P4_GPIO_FUNC_OUT_SEL(pin)  (P4_GPIO_BASE + 0x558u + 4u * (pin)) /* BIT10=OEN_SEL, [8:0]=OUT_SEL */
#define P4_IO_MUX_PIN(pin)         (P4_IO_MUX_BASE + 0x04u + 4u * (pin))
#define P4_IOMUX_GPIO_FN           (1u << 12) /* PIN_FUNC_GPIO = 1 */
#define P4_GPIO_SIMPLE_OUT_SIG     256u       /* SIG_GPIO_OUT_IDX = 256 */
#define P4_GPIO_OEN_SEL            P4_BIT(10) /* GPIO_FUNC0_OEN_SEL = BIT(10) */
#define P4_GPIO_IN_SEL_EN          P4_BIT(7)  /* GPIO_SIGn_IN_SEL = BIT(7) */
#define P4_GPIO_SIG_I2C0_SCL       68u        /* I2C0_SCL_PAD_{IN,OUT}_IDX = 68 */
#define P4_GPIO_SIG_I2C0_SDA       69u        /* I2C0_SDA_PAD_{IN,OUT}_IDX = 69 */
#define P4_GPIO_SIG_LEDC_CH0       126u       /* LEDC_LS_SIG_OUT_PAD_OUT0_IDX = 126 */

/* Thermal safety ceiling (DAC=15, offset=0: T(C) = 0.4386*raw - 20.52; temperature_sensor_ll.h:40-43).
 * raw=32 (~-6.5 C), raw=195 (~65.0 C, margin below 68 C ceiling). */
#define P4_TSENS_RAW_MIN           32u
#define P4_TSENS_RAW_MAX           195u

/* Pure C helpers (host-testable) */
int p4_mcp_pin_allowed(u32 pin, int want_output);
int p4_mcp_adc_channel_pin(u32 ch);
i32 p4_tsens_raw_to_c_x100(u32 raw);

#if !defined(EBM_HOST)
static inline void p4_fence(void)
{
    __asm__ volatile("fence iorw, iorw" ::: "memory");
}

static inline int p4_cache_sync(u32 map, u32 addr, u32 size, u32 op_bit)
{
    /* ESP32-P4 cache writeback erratum (esp_rom_cache_writeback_esp32p4.c):
     * writeback (BIT2) and writeback-invalidate (BIT3) require triggering
     * CACHE_SYNC_CTRL + polling CACHE_SYNC_DONE twice sequentially. */
    u32 passes = (op_bit & (P4_BIT(2) | P4_BIT(3))) ? 2u : 1u;
    u32 lim = (u32)CPU_MHZ * 10000u;
    REG(P4_CACHE_SYNC_MAP)  = map & 0x3Fu;
    REG(P4_CACHE_SYNC_ADDR) = addr;
    REG(P4_CACHE_SYNC_SIZE) = size;
    for (u32 pass = 0u; pass < passes; ++pass) {
        p4_fence();
        REG(P4_CACHE_SYNC_CTRL) = op_bit;
        p4_fence();
        u32 t0 = cycles();
        while (!(REG(P4_CACHE_SYNC_CTRL) & P4_BIT(4))) { /* CACHE_SYNC_DONE */
            if ((u32)(cycles() - t0) >= lim) return 0;
        }
    }
    p4_fence();
    return 1;
}

static inline void p4_gpio_pad_cfg(u32 pin, int input_en, int pull_up, int pull_down, u32 drive)
{
    if (pin > P4_GPIO_MAX) return;
    u32 v = P4_IOMUX_GPIO_FN | ((drive & 3u) << 10);
    if (input_en)  v |= P4_BIT(9);
    if (pull_up)   v |= P4_BIT(8);
    if (pull_down) v |= P4_BIT(7);
    REG(P4_IO_MUX_PIN(pin)) = v;
}

static inline void p4_gpio_set_open_drain(u32 pin, int od)
{
    if (pin > P4_GPIO_MAX) return;
    if (od) REG(P4_GPIO_PIN(pin)) |= P4_BIT(2);
    else    REG(P4_GPIO_PIN(pin)) &= ~P4_BIT(2);
}

static inline void p4_gpio_out_enable(u32 pin, int en)
{
    if (pin > P4_GPIO_MAX) return;
    if (pin < 32u) REG(en ? P4_GPIO_ENABLE_W1TS : P4_GPIO_ENABLE_W1TC) = P4_BIT(pin);
    else           REG(en ? P4_GPIO_ENABLE1_W1TS : P4_GPIO_ENABLE1_W1TC) = P4_BIT(pin - 32u);
}

static inline void p4_gpio_write(u32 pin, int level)
{
    if (pin > P4_GPIO_MAX) return;
    if (pin < 32u) REG(level ? P4_GPIO_OUT_W1TS : P4_GPIO_OUT_W1TC) = P4_BIT(pin);
    else           REG(level ? P4_GPIO_OUT1_W1TS : P4_GPIO_OUT1_W1TC) = P4_BIT(pin - 32u);
}

static inline int p4_gpio_read(u32 pin)
{
    if (pin > P4_GPIO_MAX) return 0;
    if (pin < 32u) return (int)((REG(P4_GPIO_IN) >> pin) & 1u);
    return (int)((REG(P4_GPIO_IN1) >> (pin - 32u)) & 1u);
}

static inline void p4_gpio_route_out(u32 pin, u32 sig, int force_oen)
{
    if (pin > P4_GPIO_MAX) return;
    u32 v = sig & 0x1FFu;
    if (force_oen) v |= P4_GPIO_OEN_SEL;
    REG(P4_GPIO_FUNC_OUT_SEL(pin)) = v;
}

static inline void p4_gpio_route_in(u32 sig, u32 pin)
{
    if (pin > P4_GPIO_MAX) return;
    REG(P4_GPIO_FUNC_IN_SEL(sig)) = P4_GPIO_IN_SEL_EN | (pin & 0x3Fu);
}

/* Boot, analog I2C, SYSTIMER, TSENS, and serial extensions */
u32  p4_chip_rev(void);
void p4_i2c_ana_init(void);
u8   p4_i2c_ana_read(u8 block, u8 reg);
int  p4_i2c_ana_write(u8 block, u8 reg, u8 val);
int  p4_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val);
void p4_systimer_init(void);
u32  p4_uptime_us(void);
u32  p4_tsens_read_raw(void);
i32  p4_tsens_efuse_delta_x10(void);
u32 p4_adc_start_value(void);
i32  p4_tsens_cal_c_x100(u32 raw);
int  p4_serial_getc_nb(u8 *out);
void p4_wait_usb_host_attach(void);
void last_log(void);
#endif /* !EBM_HOST */

#endif
