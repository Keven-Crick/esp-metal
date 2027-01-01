/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Receive-only radio of the ESP32-C5: rf_rx.c drives it, rf_math.c has the arithmetic, stream.c what streaming programs need.
 * rf_rx.c was worked out by analysing Espressif's libphy.a, which is under Apache-2.0. What came from where: docs/C5_RADIO.md.
 *
 * Nothing here can transmit: the transmitter's power, its clock and its two analog blocks are refused. */
#ifndef EBM_C5_RF_RX_H
#define EBM_C5_RF_RX_H

#include "ebm_c5.h"

#define C5_HP_SYSTEM_BASE     0x60095000u
#define C5_HP_SRAM_USAGE_CONF (C5_HP_SYSTEM_BASE + 0x004u) /* [11:8] mac-dump SRAM mux, [16] +64KB offset */
#define C5_MODEM_FE_BASE      0x600A0000u
#define C5_MODEM_BB_BASE      0x600A7000u
#define C5_I2C_ANA_MST_BASE   0x600AF800u

/* Power of the radio in C5_PMU_RF_PWC, besides what ebm_c5.h names */
#define C5_PMU_XPD_CKGEN5G         EBM_BIT(23)
#define C5_PMU_XPD_TC5G_I2C        EBM_BIT(24)
#define C5_PMU_XPD_RX5G_I2C        EBM_BIT(25)
#define C5_PMU_XPD_TXRF_I2C_FORBIDDEN C5_PMU_XPD_TXRF_I2C /* never set */
#define C5_PMU_XPD_RFRX_PBUS       EBM_BIT(29)
#define C5_PMU_XPD_CKGEN_I2C       EBM_BIT(30)
#define C5_PMU_XPD_PLL_I2C         EBM_BIT(31)

/* ---- Internal Analog I2C Blocks (RX/PLL/CKGEN only; TX blocks forbidden) ---- */
#define C5_I2C_BLK_ULP             0x61u /* 97  */
#define C5_I2C_BLK_RFPLL_SDM       0x63u /* 99  */
#define C5_I2C_BLK_CKGEN6G         0x65u /* 101 */
#define C5_I2C_BLK_BBPLL           0x66u /* 102 */
#define C5_I2C_BLK_TXRF_FORBIDDEN  0x67u /* 103 - NEVER WRITE */
#define C5_I2C_BLK_CKGEN2G         0x68u /* 104 */
#define C5_I2C_BLK_SAR_ADC         0x69u /* 105 */
#define C5_I2C_BLK_BIAS            0x6Au /* 106 */
#define C5_I2C_BLK_BBTOP           0x6Bu /* 107 */
#define C5_I2C_BLK_TXTOP_FORBIDDEN 0x6Eu /* 110 - NEVER WRITE */

/* ---- MODEM_SYSCON_CLK_CONF1 TX DAC Forbidden Bit ---- */
#define C5_MODEM_CLK_FE_DAC_FORBIDDEN EBM_BIT(21)
#define C5_MODEM_CLK_FE_ADC_EN        EBM_BIT(20)

typedef struct {
    u32 freq_mhz;
    u32 sdm_word;
    u32 vco_mhz_x10;
    u8  band_5g;
    u8  tm7;
    u8  retries;
    u8  cal_ok;
    u8  reg10;
    u8  reg11_cap;
    u8  reg12_st;
    u8  reg13;
    u8  reg14;
    u8  bias0;
    u8  sdm19;
    u8  tx_touched;
} c5_rfpll_point_t;

typedef struct {
    i32 i_dc;
    i32 q_dc;
    i32 sum_i;
    i32 sum_q;
    u32 p_raw;
    i32 p_ac;
    i32 p_ac_q4;
    i32 hw_nf_q2;
    u32 samples;
    u32 pmu_rf_pwc;
    u8  iq_done;
    u8  tx_touched;
    u16 pad;
} c5_rx_meas_t;

typedef struct {
    u32 rf_khz;
    u32 lo_mhz;
    i32 lo_off_khz;
    u32 vco_mhz_x10;
    u32 sdm_word;
    u8  harm_num;
    u8  harm_den;
    u8  band_5g;
    u8  in_vco_span;
} c5_harmonic_plan_t;

/* The transmitter's power and its clock. These bits always have to be 0. */
#define C5_TX_POWER (C5_PMU_XPD_TXRF_I2C_FORBIDDEN | C5_PMU_XPD_TC5G_I2C)
#define C5_TX_CLOCK C5_MODEM_CLK_FE_DAC_FORBIDDEN

/* ---- rf_math.c: no registers, also runs on a PC ---- */
u32 c5_rfpll_calc_sdm(u32 freq_mhz, i32 offset_khz, u32 xtal_mhz, u8 band_5g);
u32 c5_rfpll_calc_vco_mhz_x10(u32 freq_mhz, u8 band_5g);
int c5_rfpll_cap_in_fail_band(u8 reg11);
int c5_rfpll_is_locked(u8 reg10, u8 reg11);
i32 c5_rx_calc_power_q4(i32 sum_i, i32 sum_q, u32 p_sum, u32 denom);
u32 c5_rx_mean_power_q4(u64 sum_p, u64 sum_dc2, u32 m, u32 n);
int c5_rfpll_plan_harmonic_khz(u32 rf_khz, u8 harm_num, u8 harm_den, u8 band_5g, c5_harmonic_plan_t *out);
int c5_i2c_block_is_rx_safe(u8 block);
int c5_pmu_rf_pwc_is_rx_safe(u32 val);

#if !defined(EBM_HOST)
/* ---- rf_rx.c ---- */
void c5_modem_icg_enable(void);
u8   c5_i2c_ana_read(u8 block, u8 reg);
int  c5_i2c_ana_write(u8 block, u8 reg, u8 val);
int  c5_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val);
int  c5_rf_rx_init(void);
void c5_rf_rx_deinit(void);
int  c5_rfpll_tune_rx_khz(u32 freq_mhz, i32 offset_khz, u8 band_5g, i8 tm7_override,
                          u8 r6_hi, i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out);
int  c5_rfpll_tune_rx_ex(u32 freq_mhz, u8 band_5g, i8 tm7_override, u8 r6_hi,
                         i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out);
int  c5_rfpll_tune_rx(u32 freq_mhz, u8 band_5g, i8 tm7_override, u32 sdm_override,
                      c5_rfpll_point_t *out);
int  c5_rx_set_gain(u8 band_5g, u32 gain_code);
int  c5_rx_set_lna_vga(u8 band_5g, u32 freq_mhz, int lna_on, u32 lna_mix, u32 vga_therm);
void c5_rx_iq_start(u32 n_samples, int fast_rearm);
int  c5_rx_iq_done(void);
void c5_rx_iq_prepare(u32 n_samples, u32 words[2]);

/* The next window, after c5_rx_iq_prepare(). */
static inline void c5_rx_iq_again(const u32 words[2])
{
    REG(C5_MODEM_FE_BASE + 0x450u) = words[0];
    REG(C5_MODEM_FE_BASE + 0x450u) = words[1];
}

/* The registers with C5_TX_POWER and C5_TX_CLOCK. Two reads, for loops that have time for only one at once. */
static inline u32 c5_tx_power(void) { return REG(C5_PMU_RF_PWC); }
static inline u32 c5_tx_clock(void) { return REG(C5_MODEM_SYSCON_BASE + 0x14u); }
void c5_rf_tx_touched(void); /* one of them was not 0: from now on, c5_rx_tx_is_clean() always says no */

void c5_rx_iq_read_stop(int fast_rearm, i32 *out_sum_i, i32 *out_sum_q, u32 *out_p_sum);
int  c5_rx_iq_window(u32 n_samples, int fast_rearm, i32 *out_sum_i, i32 *out_sum_q,
                     u32 *out_p_sum, u32 *out_int_cyc);
int  c5_rx_measure_power(u32 n_samples, c5_rx_meas_t *out);
void c5_rx_null_offset(int measure, i32 left[2]);
int  c5_rx_tx_is_clean(void);
u32  c5_rf_tx_touched_count(void);

/* ---- stream.c: raw packets, a fast CRC-32C and a quick look at the temperature ---- */
extern u32 g_crc_tab[256];
void c5_crc32c_table_init(void);
u32  c5_crc32c_fast(u32 init, const u8 *buf, u32 len);

/* One more byte, after c5_crc32c_table_init(). */
static inline u32 c5_crc32c_byte(u32 c, u32 b)
{
    return g_crc_tab[(c ^ b) & 255u] ^ (c >> 8);
}

/* Call flush() before the first of these and c5_usb_drain() after the last, because put() keeps its own count. */
int  c5_usb_can_write(void);
void c5_usb_put_part(const u8 *data, u32 len, int end);
int  c5_usb_write_all(const u8 *data, u32 len, int end);
int  c5_usb_drain(void);

void c5_tsens_power(int on);
static inline u32 c5_tsens_now(void) { return REG(C5_APB_SARADC_BASE + 0x58u) & 0xFFu; }
u32  c5_tsens_raw_too_hot(void);
void snumber(i32 x);
void hex2(u32 x);
#endif

#endif
