/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* STRICTLY RX-ONLY / PASSIVE HARDWARE INSPECTION PRIMITIVES.
 * Zero RF TX registers are referenced or modified anywhere in this file.
 * See ../../DISCLAIMER.md for responsible use and local radio law. */
#include "ebm_radio_inspect.h"

u32 ebm_clk_est_hz(u32 xtal_hz, u32 cali_cycles, u32 cali_val)
{
    /* TIMG0_RTCCALICFG1 reports XTAL ticks elapsed during cali_cycles of the target clock:
     *   f_target = (xtal_hz * cali_cycles) / cali_val
     * Compute via pure 32-bit binary division to avoid 64-bit libgcc __udivdi3. */
    if (xtal_hz == 0u || cali_cycles == 0u || cali_val == 0u) return 0u;
    u64 num = (u64)xtal_hz * (u64)cali_cycles;
    u64 rem = 0u;
    u32 q = 0u;
    for (int bit = 63; bit >= 0; --bit) {
        rem = (rem << 1) | ((num >> bit) & 1u);
        if (bit < 32) q <<= 1;
        if (rem >= (u64)cali_val) {
            rem -= (u64)cali_val;
            if (bit < 32) q |= 1u;
            else return 0xffffffffu; /* saturates 32-bit Hz */
        }
    }
    return q;
}

int ebm_sar_compute_stats(const u16 *samples, u32 count, u8 channel, ebm_sar_stats_t *out)
{
    if (!samples || !out || count < 2u || count > 1024u || (count & (count - 1u)) != 0u) {
        return 0;
    }
    u32 shift = 0u;
    while ((1u << shift) < count) shift++;

    u16 mn = 0xffffu;
    u16 mx = 0u;
    u32 sum = 0u;
    for (u32 i = 0u; i < count; ++i) {
        u16 s = samples[i] & 0x0fffu; /* 12-bit SAR ADC code */
        if (s < mn) mn = s;
        if (s > mx) mx = s;
        sum += (u32)s;
    }
    /* mean_q8 = (sum * 256) / count = (sum << 8) >> shift */
    u32 mean_q8 = (sum << 8) >> shift;

    /* Sum of squared deviations in Q16: diff_q8 = (s << 8) - mean_q8.
     * Max |diff_q8| <= 4095*256 < 2^20; squared < 2^40; sum over <=1024 < 2^50 (fits u64). */
    u64 sum_sq_q16 = 0u;
    for (u32 i = 0u; i < count; ++i) {
        i32 s_q8 = (i32)((u32)(samples[i] & 0x0fffu) << 8);
        i64 d = (i64)s_q8 - (i64)mean_q8;
        sum_sq_q16 += (u64)(d * d);
    }
    /* var_q8 = (sum_sq_q16 >> 8) / count = sum_sq_q16 >> (8 + shift) */
    u64 var_q8_64 = sum_sq_q16 >> (8u + shift);

    out->min_code = mn;
    out->max_code = mx;
    out->mean_q8 = mean_q8;
    out->var_q8 = (var_q8_64 > 0xffffffffu) ? 0xffffffffu : (u32)var_q8_64;
    out->count = count;
    out->channel = channel;
    out->valid = 1u;
    out->pad = 0u;
    return 1;
}

int ebm_rx_ring_validate(const ebm_rx_ring_desc_t *desc)
{
    if (!desc) return 0;
    if (desc->magic != EBM_RX_ONLY_MAGIC) return 0;
    if (!(desc->flags & EBM_RX_FLAG_RX_ONLY)) return 0;
    if (desc->flags & EBM_RX_FLAG_CLOSED_PHY) return 0;
    if (desc->tx_reg_count != 0u) return 0;
    if (desc->sample_kind != (u32)EBM_RX_KIND_SAR_SCALAR &&
        desc->sample_kind != (u32)EBM_RX_KIND_BASEBAND_IQ) {
        return 0;
    }
    if (desc->ring_bus_addr == 0u || (desc->ring_bus_addr & 15u) != 0u) return 0;
    if (desc->block_bytes == 0u || (desc->block_bytes & 3u) != 0u || desc->block_bytes > 4092u) {
        return 0;
    }
    if (desc->block_count < 2u || (desc->block_count & (desc->block_count - 1u)) != 0u) return 0;
    if (desc->sample_rate_hz == 0u) return 0;
    /* Guard: scalar SAR sample rates are bounded below 2 MS/s; baseband IQ requires explicit kind. */
    if (desc->sample_kind == (u32)EBM_RX_KIND_SAR_SCALAR && desc->sample_rate_hz > 2000000u) {
        return 0;
    }
    return 1;
}

int ebm_rx_ring_init_sar_desc(ebm_rx_ring_desc_t *desc, u32 ring_addr,
                              u32 block_bytes, u32 block_count, u32 sample_rate_hz,
                              const ebm_clk_inspect_t *clk)
{
    if (!desc) return 0;
    desc->magic = EBM_RX_ONLY_MAGIC;
    desc->flags = EBM_RX_FLAG_RX_ONLY | EBM_RX_FLAG_EBM1_FRAMED;
    desc->sample_kind = (u32)EBM_RX_KIND_SAR_SCALAR;
    desc->ring_bus_addr = ring_addr;
    desc->block_bytes = block_bytes;
    desc->block_count = block_count;
    desc->sample_rate_hz = sample_rate_hz;
    desc->cali_slow_val = (clk && clk->cali_slow_val) ? clk->cali_slow_val : 0u;
    desc->tsens_raw = clk ? clk->tsens_raw : 0u;
    desc->tx_reg_count = 0u;
    return ebm_rx_ring_validate(desc);
}

#if !defined(EBM_HOST)

#if defined(LX6)
#define TIMG0_CALI0   0x3ff5f068u
#define TIMG0_CALI1   0x3ff5f06cu
#define RD_SYSCLK     0x3ff48070u
#define RD_CPUPER     0x3ff0003cu
#define RD_RTCCLK     0x3ff48070u
#elif defined(S3)
#define TIMG0_CALI0   0x6001f068u
#define TIMG0_CALI1   0x6001f06cu
#define RD_SYSCLK     0x600c0060u
#define RD_CPUPER     0x600c0010u
#define RD_RTCCLK     0x60008074u
#else /* C3 */
#define TIMG0_CALI0   0x6001f068u
#define TIMG0_CALI1   0x6001f06cu
#define RD_SYSCLK     0x600c0058u
#define RD_CPUPER     0x600c0008u
#define RD_RTCCLK     0x60008070u
#endif

static int timg0_cali_once(u32 clk_sel, u32 cali_cycles, u32 *out_val)
{
    if (!out_val || cali_cycles == 0u || cali_cycles > 0x7fffu) return 0;
    /* One-shot calibration: START_CYCLING=0, CLK_SEL=clk_sel, MAX=cali_cycles.
     * On ESP32-S3, RTC_CALI_RDY (bit 15) stays high from the previous run until
     * START transitions 0 -> 1 and propagates across the slow-clock CDC boundary.
     * Therefore: clear START, wait briefly, assert START=1, wait for RDY to drop
     * low (confirming the new measurement started), then wait for RDY=1. */
    u32 base = ((clk_sel & 3u) << 13) | ((cali_cycles & 0x7fffu) << 16);
    EBM_REG(TIMG0_CALI0) = base;
    ebm_memw();
    delay_us(150);

    EBM_REG(TIMG0_CALI0) = base | EBM_BIT(31); /* TIMG_RTC_CALI_START */
    ebm_memw();

    u32 t_arm = cycles();
    u32 arm_limit = 500u * (u32)CPU_MHZ;
    while ((EBM_REG(TIMG0_CALI0) & EBM_BIT(15)) && (u32)(cycles() - t_arm) < arm_limit) {}

    u32 t0 = cycles();
    u32 limit = 50000u * (u32)CPU_MHZ; /* 50 ms fail-closed ceiling */
    while (!(EBM_REG(TIMG0_CALI0) & EBM_BIT(15))) {
        if ((u32)(cycles() - t0) >= limit) {
            EBM_REG(TIMG0_CALI0) = base;
            return 0;
        }
    }
    u32 val = (EBM_REG(TIMG0_CALI1) >> 7) & 0x01ffffffu;
    EBM_REG(TIMG0_CALI0) = base;
    ebm_memw();
    *out_val = val;
    return (val != 0u);
}

int ebm_radio_inspect_clocks(ebm_clk_inspect_t *out, u32 cali_cycles)
{
    if (!out) return 0;
    if (cali_cycles < 4u || cali_cycles > 4096u) cali_cycles = 64u;

    out->sysclk_reg = EBM_REG(RD_SYSCLK);
    out->cpu_per_reg = EBM_REG(RD_CPUPER);
    out->rtc_clk_reg = EBM_REG(RD_RTCCLK);
    out->cali_cycles = cali_cycles;
    out->xtal_hz_nominal = 40000000u;
    out->tsens_raw = temperature();
    out->tx_touched = 0u;
    out->pad = 0u;

    u32 v_slow = 0u, v_fast = 0u;
    out->slow_valid = timg0_cali_once(0u, cali_cycles, &v_slow) ? 1u : 0u;
    /* Temporarily ungate RC_FAST_DIV_CLK (CK8M_FORCE_PU | DIG_CLK8M_EN | DIG_CLK8M_D256_EN)
     * in RTC_CNTL_CLK_CONF_REG so TIMG0 clk_sel=1 (RC_FAST / 256) clocks cleanly, then restore. */
    u32 saved_rtc_clk = EBM_REG(RD_RTCCLK);
#if defined(S3) || defined(C3)
    EBM_REG(RD_RTCCLK) = (saved_rtc_clk & ~(EBM_BIT(25) | EBM_BIT(7) | EBM_BIT(6))) |
                         EBM_BIT(26) | EBM_BIT(10) | EBM_BIT(9);
#else
    EBM_REG(RD_RTCCLK) = (saved_rtc_clk & ~EBM_BIT(25)) |
                         EBM_BIT(26) | EBM_BIT(10) | EBM_BIT(9);
#endif
    ebm_memw();
    delay_us(150);
    out->fast_valid = timg0_cali_once(1u, cali_cycles, &v_fast) ? 1u : 0u;
    EBM_REG(RD_RTCCLK) = saved_rtc_clk;
    ebm_memw();
    out->cali_slow_val = v_slow;
    out->cali_fast_val = v_fast;
    out->est_slow_hz = out->slow_valid ? ebm_clk_est_hz(40000000u, cali_cycles, v_slow) : 0u;
    out->est_fast_hz = out->fast_valid ? ebm_clk_est_hz(40000000u, cali_cycles, v_fast) : 0u;
    return (out->slow_valid || out->fast_valid);
}

static int sar_read_one_raw(u32 channel, u16 *out_code)
{
    u32 t0 = cycles();
    u32 limit = 2000u * (u32)CPU_MHZ;
#if defined(S3)
    u32 base = EBM_BIT(31) | ((1u << channel) << 19) | EBM_BIT(18);
    EBM_REG(0x6000880cu) = base;
    ebm_memw();
    EBM_REG(0x6000880cu) = base | EBM_BIT(17);
    while (!(EBM_REG(0x6000880cu) & EBM_BIT(16))) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    *out_code = (u16)(EBM_REG(0x6000880cu) & 0x0fffu);
    EBM_REG(0x6000880cu) = base;
    return 1;
#elif defined(C3)
    EBM_REG(0x6004004cu) = EBM_BIT(31); /* clear ADC1_DONE */
    u32 cfg = EBM_BIT(31) | ((channel & 0xfu) << 25) | (3u << 23); /* 11 dB atten */
    EBM_REG(0x60040020u) = cfg;
    ebm_memw();
    EBM_REG(0x60040020u) = cfg | EBM_BIT(29); /* ONETIME_START */
    while (!(EBM_REG(0x60040044u) & EBM_BIT(31))) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    *out_code = (u16)(EBM_REG(0x6004002cu) & 0x0fffu);
    EBM_REG(0x60040020u) = cfg;
    EBM_REG(0x6004004cu) = EBM_BIT(31);
    return 1;
#else /* LX6 */
    u32 base = EBM_BIT(31) | ((1u << channel) << 19) | EBM_BIT(18);
    EBM_REG(0x3ff48854u) = base;
    ebm_memw();
    EBM_REG(0x3ff48854u) = base | EBM_BIT(17);
    while (!(EBM_REG(0x3ff48854u) & EBM_BIT(16))) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    *out_code = (u16)(EBM_REG(0x3ff48854u) & 0x0fffu);
    return 1;
#endif
}

int ebm_radio_sar_noise_floor(u32 adc1_channel, u32 count_pow2, u16 *scratch, ebm_sar_stats_t *out)
{
    if (!scratch || !out || count_pow2 < 2u || count_pow2 > 1024u ||
        (count_pow2 & (count_pow2 - 1u)) != 0u) {
        return 0;
    }
    out->valid = 0u;
#if defined(S3)
    if (adc1_channel > 9u) return 0;
    u32 pin = adc1_channel + 1u;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    u32 sv_rtc = EBM_REG(0x60008488u + 4u * adc1_channel);
    u32 sv_pwr = EBM_REG(0x6000883cu);
    u32 sv_att = EBM_REG(0x60008814u);
    /* Configure analog pad with weak internal pull-down (zero strong drive),
     * power up SAR I2C + SARADC FORCE_XPD_SAR=3 (UP), 11 dB atten. */
    EBM_REG(0x60004028u) = EBM_BIT(pin); /* GPIO_ENABLE_W1TC */
    EBM_REG(0x60009004u + 4u * pin) = EBM_BIT(12);
    EBM_REG(0x60008488u + 4u * adc1_channel) = EBM_BIT(19) | EBM_BIT(28);
    EBM_REG(0x60008034u) |= EBM_BIT(22); /* RTC_CNTL_SAR_I2C_PU */
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30); /* SENS_SARADC_CLK_EN */
    EBM_REG(0x6000883cu) = (sv_pwr & ~(3u << 29)) | EBM_BIT(31) | (3u << 29);
    EBM_REG(0x60008810u) &= ~EBM_BIT(31); /* SAR1_DIG_FORCE=0 (RTC single-shot) */
    (void)adc_start_value(); /* otherwise the readings start where the program before has left it */
    EBM_REG(0x60008800u) = (EBM_REG(0x60008800u) & ~(EBM_BIT(28) | 0xffu)) | EBM_BIT(18) | 2u; /* not inverted on this chip */
    EBM_REG(0x60008814u) = (sv_att & ~(3u << (2u * adc1_channel))) | (3u << (2u * adc1_channel));
    ebm_memw();
    delay_us(500);
#elif defined(C3)
    if (adc1_channel > 4u) return 0;
    u32 pin = adc1_channel;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    u32 sv_sens = EBM_REG(0x6000811cu);
    u32 sv_ctrl = EBM_REG(0x60040000u);
    /* Configure analog pad with weak internal pull-down, power up SAR I2C + XPD_SAR_FORCE=3 (UP),
     * 80 MHz APB / 16 = 5 MHz SAR clock. */
    EBM_REG(0x60004028u) = EBM_BIT(pin);
    EBM_REG(0x60009004u + 4u * pin) = EBM_BIT(12) | EBM_BIT(7);
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(28);
    EBM_REG(0x60008034u) |= EBM_BIT(22); /* RTC_CNTL_SAR_I2C_PU */
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x6000811cu) = (sv_sens & ~(3u << 30)) | (3u << 30); /* FORCE_XPD_SAR=3 */
    EBM_REG(0x60040054u) = (2u << 21) | EBM_BIT(20) | 15u; /* APB 80 MHz / 16 = 5 MHz */
    EBM_REG(0x60040000u) = (sv_ctrl & ~(3u << 27)) | (3u << 27) | EBM_BIT(6);
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;
    (void)adc_start_value();
    ebm_memw();
    delay_us(500);
#else /* LX6 */
    if (adc1_channel > 7u) return 0;
    u32 sv_read  = EBM_REG(0x3ff48800u);
    u32 sv_wait1 = EBM_REG(0x3ff48808u);
    u32 sv_wait2 = EBM_REG(0x3ff4880cu);
    u32 sv_mctrl = EBM_REG(0x3ff48810u);
    u32 sv_force = EBM_REG(0x3ff4882cu);
    u32 sv_att   = EBM_REG(0x3ff48834u);
    u32 sv_tc1   = EBM_REG(0x3ff48858u);
    u32 sv_hall  = EBM_REG(0x3ff48478u);
    u32 sv_spad  = EBM_REG(0x3ff4847cu);
    u32 sv_xtal  = EBM_REG(0x3ff4848cu);
    /* Disable Hall sensor & LNA amp (TRM adc_ll_amp_disable + adc_ll_hall_disable),
     * route analog RTC mux on CH0 (GPIO36) or CH4 (GPIO32), power up SAR1 (FORCE_XPD_SAR=3),
     * 12-bit width, 11 dB atten, SAR1_DATA_INV=1, RTC SW single-shot. */
    EBM_REG(0x3ff48858u) = sv_tc1 | EBM_BIT(27) | EBM_BIT(26); /* HALL_PHASE_FORCE | XPD_HALL_FORCE */
    EBM_REG(0x3ff48478u) = sv_hall & ~EBM_BIT(31);             /* XPD_HALL = 0 */
    if (adc1_channel == 0u) {
        EBM_REG(0x3ff4847cu) = (sv_spad & ~EBM_BIT(19)) | EBM_BIT(27); /* SENSE1_MUX_SEL=1, IE=0 */
    } else if (adc1_channel == 4u) {
        /* GPIO32 (X32P): X32P_MUX_SEL=BIT(17), X32P_RUE|RDE=BIT(22)|BIT(23) weak mid-rail, FUN_IE=0 */
        EBM_REG(0x3ff4848cu) = (sv_xtal & ~(EBM_BIT(19) | EBM_BIT(5))) | EBM_BIT(17) | EBM_BIT(22) | EBM_BIT(23);
    } else if (adc1_channel == 5u) {
        /* GPIO33 (X32N): X32N_MUX_SEL=BIT(18), X32N_RUE|RDE=BIT(27)|BIT(28) weak mid-rail, FUN_IE=0 */
        EBM_REG(0x3ff4848cu) = (sv_xtal & ~(EBM_BIT(19) | EBM_BIT(11))) | EBM_BIT(18) | EBM_BIT(27) | EBM_BIT(28);
    }
    EBM_REG(0x3ff48808u) = (1u << 16) | 1u; /* SAR_AMP_WAIT1=1, WAIT2=1 */
    EBM_REG(0x3ff48810u) = sv_mctrl & ~0x0fffu; /* disable AMP FSMs */
    EBM_REG(0x3ff4880cu) = (sv_wait2 & ~((3u << 18) | (3u << 16) | 0xffffu)) |
                           (3u << 18) | (2u << 16) | 1u; /* XPD_SAR=PU(3), XPD_AMP=PD(2), WAIT3=1 */
    EBM_REG(0x3ff4882cu) = (sv_force & ~3u) | EBM_BIT(10) | 3u; /* SARCLK_EN | 12-bit */
    EBM_REG(0x3ff48800u) = (sv_read & ~(EBM_BIT(27) | (3u << 16) | 0xffu)) |
                           EBM_BIT(28) | EBM_BIT(18) | (3u << 16) | 2u; /* INV | CLK_GATED | 12b | div=2 */
    EBM_REG(0x3ff48834u) = (sv_att & ~(3u << (2u * adc1_channel))) | (3u << (2u * adc1_channel));
    ebm_memw();
    delay_us(500);
#endif
    int ok = 1;
    u16 dummy = 0u;
    for (u32 w = 0u; w < 2u; ++w) {
        if (!sar_read_one_raw(adc1_channel, &dummy)) { ok = 0; break; }
    }
    for (u32 i = 0u; ok && i < count_pow2; ++i) {
        if (!sar_read_one_raw(adc1_channel, &scratch[i])) { ok = 0; break; }
    }
#if defined(S3)
    EBM_REG(0x60008814u) = sv_att;
    EBM_REG(0x6000883cu) = sv_pwr;
    EBM_REG(0x60008488u + 4u * adc1_channel) = sv_rtc;
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
    ebm_memw();
#elif defined(C3)
    EBM_REG(0x60040000u) = sv_ctrl;
    EBM_REG(0x6000811cu) = sv_sens;
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
    ebm_memw();
#else /* LX6 */
    EBM_REG(0x3ff48834u) = sv_att;
    EBM_REG(0x3ff48800u) = sv_read;
    EBM_REG(0x3ff4882cu) = sv_force;
    EBM_REG(0x3ff4880cu) = sv_wait2;
    EBM_REG(0x3ff48810u) = sv_mctrl;
    EBM_REG(0x3ff48808u) = sv_wait1;
    EBM_REG(0x3ff4848cu) = sv_xtal;
    EBM_REG(0x3ff4847cu) = sv_spad;
    EBM_REG(0x3ff48478u) = sv_hall;
    EBM_REG(0x3ff48858u) = sv_tc1;
    ebm_memw();
#endif
    if (!ok) return 0;
    return ebm_sar_compute_stats(scratch, count_pow2, (u8)adc1_channel, out);
}

#else

int ebm_radio_inspect_clocks(ebm_clk_inspect_t *out, u32 cali_cycles)
{ (void)out; (void)cali_cycles; return 0; }
int ebm_radio_sar_noise_floor(u32 adc1_channel, u32 count_pow2, u16 *scratch, ebm_sar_stats_t *out)
{ (void)adc1_channel; (void)count_pow2; (void)scratch; (void)out; return 0; }

#endif
