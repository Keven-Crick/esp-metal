/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-SDK hardware definitions and API for ESP32-C5 (RV32IMAC).
 * No radio code: the transmitter's power bit is only ever cleared. */
#ifndef EBM_C5_H
#define EBM_C5_H

typedef unsigned char u8;
typedef signed char i8;
typedef unsigned short u16;
typedef signed short i16;
typedef unsigned int u32;
typedef signed int i32;
typedef unsigned long long u64;
typedef signed long long i64;

#define EBM_BIT(k) (1u << (k))

#ifndef CPU_MHZ
#define CPU_MHZ 240u
#endif
#ifndef XTAL_MHZ
#define XTAL_MHZ 48u
#endif
#ifndef HF
#define HF 0
#endif

/* ---- ESP32-C5 Peripheral Base Addresses ---- */
#define C5_SPIMEM0_BASE       0x60002000u
#define C5_SPIMEM1_BASE       0x60003000u
#define C5_I2C0_BASE          0x60004000u
#define C5_TIMG0_BASE         0x60008000u
#define C5_TIMG1_BASE         0x60009000u
#define C5_SYSTIMER_BASE      0x6000A000u
#define C5_APB_SARADC_BASE    0x6000E000u
#define C5_USJ_BASE           0x6000F000u

#define C5_IO_MUX_BASE        0x60090000u
#define C5_GPIO_BASE          0x60091000u
#define C5_PCR_BASE           0x60096000u

#define C5_MODEM_SYSCON_BASE  0x600A9C00u
#define C5_MODEM_LPCON_BASE   0x600AF000u

#define C5_PMU_BASE           0x600B0000u
#define C5_LP_CLKRST_BASE     0x600B0400u
#define C5_LP_WDT_BASE        0x600B1C00u
#define C5_EFUSE_BASE         0x600B4800u

#define C5_CACHE_BASE         0x600C8000u

/* ---- PCR Registers ---- */
#define C5_PCR_MSPI_CONF           (C5_PCR_BASE + 0x018u)
#define C5_PCR_I2C_CONF            (C5_PCR_BASE + 0x020u)
#define C5_PCR_I2C_SCLK_CONF       (C5_PCR_BASE + 0x024u)
#define C5_PCR_TG0_CONF            (C5_PCR_BASE + 0x054u)
#define C5_PCR_TG0_WDT_CLK_CONF    (C5_PCR_BASE + 0x05Cu)
#define C5_PCR_TG1_CONF            (C5_PCR_BASE + 0x060u)
#define C5_PCR_TG1_WDT_CLK_CONF    (C5_PCR_BASE + 0x068u)
#define C5_PCR_SARADC_CONF         (C5_PCR_BASE + 0x088u)
#define C5_PCR_SARADC_CLKM_CONF    (C5_PCR_BASE + 0x08Cu)
#define C5_PCR_TSENS_CLK_CONF      (C5_PCR_BASE + 0x090u)
#define C5_PCR_USB_DEVICE_CONF     (C5_PCR_BASE + 0x094u)
#define C5_PCR_MODEM_CONF          (C5_PCR_BASE + 0x108u)
#define C5_PCR_SYSCLK_CONF         (C5_PCR_BASE + 0x110u)
#define C5_PCR_CPU_FREQ_CONF       (C5_PCR_BASE + 0x118u)
#define C5_PCR_AHB_FREQ_CONF       (C5_PCR_BASE + 0x11Cu)
#define C5_PCR_APB_FREQ_CONF       (C5_PCR_BASE + 0x120u)
#define C5_PCR_SYSCLK_QUERY0       (C5_PCR_BASE + 0x124u)
#define C5_PCR_PLL_DIV_CLK_EN      (C5_PCR_BASE + 0x128u)
#define C5_PCR_BUS_CLK_UPDATE      (C5_PCR_BASE + 0x144u)
#define C5_PCR_TG_XTAL_CONF        (C5_PCR_BASE + 0x160u)
#define C5_PCR_RESET_BYPASS        (C5_PCR_BASE + 0x174u) /* bit 1: only a power-up resets the internal bus */

/* ---- PMU / LP Registers ---- */
#define C5_PMU_HP_ACT_ICG_MODEM    (C5_PMU_BASE + 0x00Cu)
#define C5_PMU_HP_ACT_CK_PWR       (C5_PMU_BASE + 0x014u)
#define C5_PMU_CORE_REGULATOR      (C5_PMU_BASE + 0x028u) /* bits 31:27 voltage code */
#define C5_PMU_LP_REGULATOR        (C5_PMU_BASE + 0x09Cu)
#define C5_PMU_HP_SLP_LP_CK_PWR    (C5_PMU_BASE + 0x0ACu)
#define C5_PMU_IMM_HP_CK_PWR       (C5_PMU_BASE + 0x0CCu)
#define C5_PMU_IMM_SLP_SYSCLK      (C5_PMU_BASE + 0x0D0u)
#define C5_PMU_IMM_MODEM_ICG       (C5_PMU_BASE + 0x0DCu)
#define C5_PMU_RF_PWC              (C5_PMU_BASE + 0x158u)
#define C5_PMU_CLK_STATE0          (C5_PMU_BASE + 0x198u)

/* PMU_RF_PWC: power of the analog bus to the ADC and the temperature sensor */
#define C5_PMU_PERIF_I2C_RSTB      EBM_BIT(26)
#define C5_PMU_XPD_PERIF_I2C       EBM_BIT(27)
#define C5_PMU_XPD_TXRF_I2C        EBM_BIT(28) /* transmitter: always cleared */

#define C5_LP_CLKRST_LP_CLK_CONF   (C5_LP_CLKRST_BASE + 0x00u)
#define C5_LP_CLKRST_RESET_CAUSE   (C5_LP_CLKRST_BASE + 0x10u)

/* ---- LP_WDT Registers ---- */
#define C5_LP_WDT_CONFIG0          (C5_LP_WDT_BASE + 0x00u)
#define C5_LP_WDT_WPROTECT         (C5_LP_WDT_BASE + 0x18u)
#define C5_LP_WDT_SWD_CONFIG       (C5_LP_WDT_BASE + 0x1Cu)
#define C5_LP_WDT_SWD_WPROTECT     (C5_LP_WDT_BASE + 0x20u)
#define C5_WDT_WKEY                0x50D83AA1u

/* ---- USB-Serial/JTAG Registers ---- */
#define C5_USJ_EP1                 (C5_USJ_BASE + 0x00u)
#define C5_USJ_EP1_CONF            (C5_USJ_BASE + 0x04u)
#define C5_USJ_FRAM_NUM            (C5_USJ_BASE + 0x24u)
#define C5_USJ_IN_EP1_ST           (C5_USJ_BASE + 0x2Cu)

/* ---- GPIO / IO_MUX Registers ---- */
#define C5_GPIO_OUT                (C5_GPIO_BASE + 0x004u)
#define C5_GPIO_OUT_W1TS           (C5_GPIO_BASE + 0x008u)
#define C5_GPIO_OUT_W1TC           (C5_GPIO_BASE + 0x00Cu)
#define C5_GPIO_ENABLE             (C5_GPIO_BASE + 0x034u)
#define C5_GPIO_ENABLE_W1TS        (C5_GPIO_BASE + 0x038u)
#define C5_GPIO_ENABLE_W1TC        (C5_GPIO_BASE + 0x03Cu)
#define C5_GPIO_IN                 (C5_GPIO_BASE + 0x064u)
#define C5_GPIO_PIN(n)             (C5_GPIO_BASE + 0x090u + 4u * (n))
#define C5_GPIO_FUNC_IN_SEL(sig)   (C5_GPIO_BASE + 0x2D4u + 4u * (sig))
#define C5_GPIO_FUNC_OUT_SEL(pin)  (C5_GPIO_BASE + 0xAD4u + 4u * (pin))
#define C5_IO_MUX_PIN(pin)         (C5_IO_MUX_BASE + 4u * (pin))

/* ---- Seeed XIAO ESP32-C5 Verified Pinout (Rev V1.1 Schematic) ---- */
#define XIAO_C5_PIN_D0_ADC0        1u
#define XIAO_C5_PIN_D1             0u
#define XIAO_C5_PIN_D2             25u
#define XIAO_C5_PIN_D3             7u
#define XIAO_C5_PIN_D4_SDA         23u
#define XIAO_C5_PIN_D5_SCL         24u
#define XIAO_C5_PIN_ADC_BAT        6u   /* ADC1_CH5, 1:2 divider via R9/R22 100K/100K */
#define XIAO_C5_PIN_ADC_CRL        26u  /* TPS22916 enable for BAT divider */
#define XIAO_C5_PIN_USER_LED       27u  /* Active-LOW yellow LED */
#define XIAO_C5_PIN_BOOT           28u
#define XIAO_C5_PIN_USB_DN         13u  /* NEVER TOUCH */
#define XIAO_C5_PIN_USB_DP         14u  /* NEVER TOUCH */

/* ---- Analog settings behind the internal I2C bus (analog_bus.c) ---- */
#define C5_ANA_REGULATORS          0x6Du /* core and low-power voltage */
#define C5_ANA_PLL                 0x66u /* 480 MHz PLL */
#define C5_ANA_SAR                 0x69u /* ADC and temperature sensor */

/* ---- Thermal Safety Ceiling ---- */
/* TSENS DAC=15 (offset=0): T(C) = 0.4386*raw - 20.52.
 * raw=195 => ~65.0 C (strict margin below 68 C ceiling); 0 => no reading. */
#define C5_TSENS_RAW_MIN           1u
#define C5_TSENS_RAW_MAX           195u

/* ---- Data Structures ---- */
typedef struct {
    u16 min_code;
    u16 max_code;
    u32 mean_q8;
    u32 var_q8;
    u32 count;
    u8  channel;
    u8  valid;
    u16 pad;
} c5_sar_stats_t;

typedef struct {
    u32 id24;
    u32 eid_lo;
    u32 eid_hi;
    u32 size_bytes;
    u32 rw_ok;
    u32 words_checked;
    u32 detected;
} c5_psram_info_t;

/* Pure math / framing helpers (host-testable!) */
u32 ebm_udiv64_32(u64 num, u32 den);
u32 c5_crc32c(u32 init, const u8 *buf, u32 len);
int c5_sar_compute_stats(const u16 *samples, u32 count, u8 channel, c5_sar_stats_t *out);
i32 c5_tsens_raw_to_c_x100(u32 raw);

#if !defined(EBM_HOST)
#define REG(a) (*(volatile u32 *)(a))

static inline void ebm_fence(void) {
    __asm__ volatile("fence iorw, iorw" ::: "memory");
}

/* Boot / timing / serial / framing */
u32  cycles(void);
void delay_us(u32 us);
void halt(void) __attribute__((noreturn));
void serial_init(void);
void save_log(void);
void send_log(void);
void last_log(void);          /* for halt() */
void put(u8 b);
void flush(void);
int  try_get(u8 *out);
void command(u8 expected);
u32  sof_cycles(void);
void text(const char *s);
void number(u32 x);
void hex8(u32 x);
void field(const char *key, u32 x);
void newline(void);
void line(const char *key, u32 x);
void frames(const u8 *samples, u32 chunk, u32 count);

/* Boot / clock / flash / XIP */
u32  flash_jedec_id(void);
u32  flash_bytes(void);
u32  c5_chip_rev(void);
u32  c5_timg0_cali(u32 clk_sel, u32 max_cycles);
int  c5_xip_test(void);

/* Peripherals */
u32  c5_tsens_read_raw(void);
i32  c5_tsens_efuse_delta_x10(void);
i32  c5_tsens_cal_c_x100(u32 raw);
u32  temperature(void);
u32  c5_gpio_test(void);
u32  c5_i2c0_scan(u32 *sda_scl_idle, u8 found_addrs[16], u32 *found_count);
u32  c5_adc_start_value(void);
int  c5_sar_adc1_noise(u32 ch, u32 count, u16 *scratch, c5_sar_stats_t *out);
void c5_xiao_bat_probe(u32 *raw_off, u32 *raw_on);
void c5_psram_probe(c5_psram_info_t *info);

/* Analog settings. Bits are msb down to lsb. */
u8   c5_ana_read(u8 block, u8 reg);
void c5_ana_write(u8 block, u8 reg, u8 value);
void c5_ana_write_bits(u8 block, u8 reg, u32 msb, u32 lsb, u32 value);
u32  c5_core_voltage(void);   /* first of all: before the clock goes up */
u32  c5_ana_start_pll(void);  /* 480 MHz, while the CPU runs from the crystal */
void c5_ana_sensors_on(void); /* power for the ADC and the temperature sensor */

int main(void);
#endif

#endif
