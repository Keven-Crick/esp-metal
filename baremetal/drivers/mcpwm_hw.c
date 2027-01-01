/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level MCPWM0 (0x6001E000) servo/motor PWM + hardware capture engine for ESP32-S3. */
#include "mcpwm_hw.h"
#include "gpio_hal.h"

int ebm_mcpwm_analyze_hbridge_log(const ebm_cap_ev_t *evs, u32 n_evs,
                                  ebm_mcpwm_hbridge_stats_t *out)
{
    if (!evs || !out || n_evs < 8u) return 0;
    out->n_cycles = 0u;
    out->per_min_ticks = 0xffffffffu; out->per_max_ticks = 0u; out->per_mean_ticks = 0u;
    out->a_hi_min_ticks = 0xffffffffu; out->a_hi_max_ticks = 0u; out->a_hi_mean_ticks = 0u;
    out->b_hi_min_ticks = 0xffffffffu; out->b_hi_max_ticks = 0u; out->b_hi_mean_ticks = 0u;
    out->red_min_ticks = 0xffffffffu; out->red_max_ticks = 0u; out->red_mean_ticks = 0u;
    out->fed_min_ticks = 0xffffffffu; out->fed_max_ticks = 0u; out->fed_mean_ticks = 0u;
    out->overlap_errors = 0u;

    /* Find first OUT0B falling edge (ch=1, edge=1) to align cycle start.
     * In active-high complementary PWM with positive RED & FED, strict cycle order is:
     *   0: (ch=1, edge=1) OUT0B fall  [start of RED dead-time]
     *   1: (ch=0, edge=0) OUT0A rise  [RED = ts[1] - ts[0]]
     *   2: (ch=0, edge=1) OUT0A fall  [A_hi = ts[2] - ts[1]; start of FED dead-time]
     *   3: (ch=1, edge=0) OUT0B rise  [FED = ts[3] - ts[2]]
     *   4: (ch=1, edge=1) OUT0B fall  [B_hi = ts[4] - ts[3]; period = ts[4] - ts[0]] */
    u32 idx = 0u;
    while (idx < n_evs && !(evs[idx].ch == 1u && evs[idx].edge == 1u)) idx++;
    if (idx + 4u >= n_evs) return 0;

    u32 sum_per = 0u, sum_ahi = 0u, sum_bhi = 0u, sum_red = 0u, sum_fed = 0u;
    while (idx + 4u < n_evs) {
        const ebm_cap_ev_t *e0 = &evs[idx + 0u];
        const ebm_cap_ev_t *e1 = &evs[idx + 1u];
        const ebm_cap_ev_t *e2 = &evs[idx + 2u];
        const ebm_cap_ev_t *e3 = &evs[idx + 3u];
        const ebm_cap_ev_t *e4 = &evs[idx + 4u];

        if (!(e0->ch == 1u && e0->edge == 1u &&
              e1->ch == 0u && e1->edge == 0u &&
              e2->ch == 0u && e2->edge == 1u &&
              e3->ch == 1u && e3->edge == 0u &&
              e4->ch == 1u && e4->edge == 1u)) {
            out->overlap_errors++;
            idx++;
            while (idx < n_evs && !(evs[idx].ch == 1u && evs[idx].edge == 1u)) idx++;
            continue;
        }

        u32 red = e1->ts - e0->ts;
        u32 ahi = e2->ts - e1->ts;
        u32 fed = e3->ts - e2->ts;
        u32 bhi = e4->ts - e3->ts;
        u32 per = e4->ts - e0->ts;

        /* Check non-overlapping causality (wrap-safe signed deltas > 0 and sum conservation). */
        if ((i32)red <= 0 || (i32)fed <= 0 || (i32)ahi <= 0 || (i32)bhi <= 0 ||
            (red + ahi + fed + bhi) != per) {
            out->overlap_errors++;
        } else {
            if (per < out->per_min_ticks) out->per_min_ticks = per;
            if (per > out->per_max_ticks) out->per_max_ticks = per;
            if (ahi < out->a_hi_min_ticks) out->a_hi_min_ticks = ahi;
            if (ahi > out->a_hi_max_ticks) out->a_hi_max_ticks = ahi;
            if (bhi < out->b_hi_min_ticks) out->b_hi_min_ticks = bhi;
            if (bhi > out->b_hi_max_ticks) out->b_hi_max_ticks = bhi;
            if (red < out->red_min_ticks) out->red_min_ticks = red;
            if (red > out->red_max_ticks) out->red_max_ticks = red;
            if (fed < out->fed_min_ticks) out->fed_min_ticks = fed;
            if (fed > out->fed_max_ticks) out->fed_max_ticks = fed;
            sum_per += per; sum_ahi += ahi; sum_bhi += bhi;
            sum_red += red; sum_fed += fed;
            out->n_cycles++;
        }
        idx += 4u;
    }

    if (out->n_cycles == 0u) return 0;
    out->per_mean_ticks  = sum_per / out->n_cycles;
    out->a_hi_mean_ticks = sum_ahi / out->n_cycles;
    out->b_hi_mean_ticks = sum_bhi / out->n_cycles;
    out->red_mean_ticks  = sum_red / out->n_cycles;
    out->fed_mean_ticks  = sum_fed / out->n_cycles;
    return (out->overlap_errors == 0u) ? 1 : 0;
}

#if !defined(EBM_HOST) && defined(S3)

#define MCPWM0_BASE         0x6001e000u
#define MP(off)             EBM_REG(MCPWM0_BASE + (off))

#define MP_CLK_CFG          MP(0x000u)
#define MP_T0_CFG0          MP(0x004u)
#define MP_T0_CFG1          MP(0x008u)
#define MP_OP_TSEL          MP(0x038u)
#define MP_GEN0_STMP_CFG    MP(0x03cu)
#define MP_GEN0_TSTMP_A     MP(0x040u)
#define MP_GEN0_TSTMP_B     MP(0x044u)
#define MP_GEN0_CFG0        MP(0x048u)
#define MP_GEN0_FORCE       MP(0x04cu)
#define MP_GEN0_A           MP(0x050u)
#define MP_GEN0_B           MP(0x054u)
#define MP_DT0_CFG          MP(0x058u)
#define MP_DT0_FED          MP(0x05cu)
#define MP_DT0_RED          MP(0x060u)
#define MP_CAP_TIMER_CFG    MP(0x0e8u)
#define MP_CAP_CH0_CFG      MP(0x0f0u)
#define MP_CAP_CH1_CFG      MP(0x0f4u)
#define MP_CAP_CH0_VAL      MP(0x0fcu)
#define MP_CAP_CH1_VAL      MP(0x100u)
#define MP_CAP_STATUS       MP(0x108u)
#define MP_UPDATE_CFG       MP(0x10cu)
#define MP_INT_RAW          MP(0x114u)
#define MP_INT_CLR          MP(0x11cu)

#define PWM0_OUT0A_SIG      160u
#define PWM0_OUT0B_SIG      161u
#define PWM0_CAP0_IN_SIG    166u
#define PWM0_CAP1_IN_SIG    167u

static int capture_servo_cycles(u32 n_cycles, ebm_mcpwm_cap_stats_t *st)
{
    st->n_cycles = 0u;
    st->high_min_ticks = 0xffffffffu; st->high_max_ticks = 0u; st->high_mean_ticks = 0u;
    st->per_min_ticks  = 0xffffffffu; st->per_max_ticks  = 0u; st->per_mean_ticks  = 0u;

    /* Enable CAP0 on both posedge (bit2) and negedge (bit1), prescale=0 (1:1). */
    MP_CAP_CH0_CFG = EBM_BIT(0) | (3u << 1);
    MP_INT_CLR = EBM_BIT(27);
    ebm_memw();

    int have_pos = 0, have_neg = 0;
    u32 t_pos = 0u, t_neg = 0u;
    u32 sum_hi = 0u, sum_per = 0u;
    u32 t0 = cycles();
    u32 to_cyc = (n_cycles + 6u) * 30000u * (u32)CPU_MHZ; /* generous 30 ms/cycle cap */

    while (st->n_cycles < n_cycles) {
        if ((u32)(cycles() - t0) > to_cyc) break;
        if (MP_INT_RAW & EBM_BIT(27)) {
            u32 val  = MP_CAP_CH0_VAL;
            u32 edge = MP_CAP_STATUS & EBM_BIT(0); /* 0 = posedge, 1 = negedge */
            MP_INT_CLR = EBM_BIT(27);
            if (edge == 0u) {
                if (have_pos && have_neg) {
                    u32 hi  = t_neg - t_pos;
                    u32 per = val - t_pos;
                    if (hi < st->high_min_ticks) st->high_min_ticks = hi;
                    if (hi > st->high_max_ticks) st->high_max_ticks = hi;
                    if (per < st->per_min_ticks) st->per_min_ticks = per;
                    if (per > st->per_max_ticks) st->per_max_ticks = per;
                    sum_hi += hi;
                    sum_per += per;
                    st->n_cycles++;
                }
                t_pos = val;
                have_pos = 1;
                have_neg = 0;
            } else {
                if (have_pos && !have_neg) {
                    t_neg = val;
                    have_neg = 1;
                }
            }
        }
    }

    MP_CAP_CH0_CFG = 0u;
    ebm_memw();
    if (st->n_cycles != n_cycles) return 0;
    st->high_mean_ticks = sum_hi / n_cycles;
    st->per_mean_ticks  = sum_per / n_cycles;
    return 1;
}

/* Exact 64-by-32 unsigned division without libgcc (__udivdi3). */
static u32 udiv64_u32(u64 num, u32 den)
{
    if (den == 0u) return 0u;
    u64 rem = 0u;
    u32 quo = 0u;
    for (int bit = 63; bit >= 0; --bit) {
        rem = (rem << 1) | ((num >> bit) & 1u);
        if (rem >= (u64)den) {
            rem -= (u64)den;
            if (bit < 32) quo |= (1u << bit);
        }
    }
    return quo;
}

int ebm_mcpwm_run_suite(u32 pin_a, u32 pin_b, ebm_mcpwm_suite_t *out)
{
    if (!out || pin_a > EBM_GPIO_MAX || pin_b > EBM_GPIO_MAX || pin_a == pin_b) return 0;
    out->all_ok = 0;

    /* Save pad & GPIO routing state for both loopback pins. */
    u32 pad_a = ebm_iomux_reg_addr(pin_a);
    u32 pad_b = ebm_iomux_reg_addr(pin_b);
    u32 sv_pad_a = EBM_REG(pad_a), sv_pad_b = EBM_REG(pad_b);
    u32 sv_out_a = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_a);
    u32 sv_out_b = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_b);
    u32 sv_in0   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * PWM0_CAP0_IN_SIG);
    u32 sv_in1   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * PWM0_CAP1_IN_SIG);

    /* Enable & reset MCPWM0 (SYSTEM_PERIP_CLK_EN0 / RST_EN0 bit 17). */
    EBM_REG(0x600c0018u) |= EBM_BIT(17);
    EBM_REG(0x600c0020u) |= EBM_BIT(17);
    ebm_memw();
    EBM_REG(0x600c0020u) &= ~EBM_BIT(17);
    ebm_memw();

    /* 0. Measure physical CAP_TIMER tick frequency directly against 240 MHz CCOUNT. */
    MP_CAP_TIMER_CFG = EBM_BIT(0);
    MP_CAP_CH0_CFG = EBM_BIT(0);
    ebm_memw();
    MP_CAP_CH0_CFG = EBM_BIT(0) | EBM_BIT(12); /* CAP0_SW */
    u32 t_c0 = cycles();
    u32 cap0 = MP_CAP_CH0_VAL;
    delay_us(10000u);
    MP_CAP_CH0_CFG = EBM_BIT(0) | EBM_BIT(12); /* CAP0_SW */
    u32 t_c1 = cycles();
    u32 cap1 = MP_CAP_CH0_VAL;
    u32 dcap = cap1 - cap0;
    u32 dcpu = t_c1 - t_c0;
    out->cap_cal_ticks = dcap;
    out->cap_cal_cpu_cyc = dcpu;
    out->cap_clk_hz = (dcpu > 0u)
        ? udiv64_u32((u64)dcap * (u64)CPU_MHZ * 1000000ull + (u64)(dcpu >> 1), dcpu)
        : 0u;
    MP_CAP_CH0_CFG = 0u;

    /* Route OUT0A -> pin_a -> CAP0 and OUT0B -> pin_b -> CAP1 internally. */
    ebm_gpio_pad_cfg(pin_a, 1, 0, 2u);
    ebm_gpio_set_open_drain(pin_a, 0);
    ebm_gpio_route_out(pin_a, PWM0_OUT0A_SIG, 1);
    ebm_gpio_out_enable(pin_a, 1);
    ebm_gpio_route_in(PWM0_CAP0_IN_SIG, pin_a);

    ebm_gpio_pad_cfg(pin_b, 1, 0, 2u);
    ebm_gpio_set_open_drain(pin_b, 0);
    ebm_gpio_route_out(pin_b, PWM0_OUT0B_SIG, 1);
    ebm_gpio_out_enable(pin_b, 1);
    ebm_gpio_route_in(PWM0_CAP1_IN_SIG, pin_b);
    ebm_memw();

    /* 1. 50 Hz Servo PWM: PLL_F160M / 160 = 1 MHz PWM_clk; Timer0 / 1 = 1 MHz PT_clk (1 us).
     * Period = 20000 ticks = 20000 us = 50.000 Hz. */
    MP_CLK_CFG = 159u;
    MP_T0_CFG0 = 0u | ((20000u - 1u) << 8);
    MP_OP_TSEL = 0u;
    MP_GEN0_STMP_CFG = 0u;
    MP_GEN0_CFG0 = 0u;
    MP_GEN0_FORCE = 0u;
    MP_GEN0_A = (2u << 0) | (1u << 4); /* UTEZ -> HIGH, UTEA -> LOW */
    MP_GEN0_B = (1u << 0);             /* UTEZ -> LOW */
    MP_DT0_CFG = EBM_BIT(15) | EBM_BIT(16); /* bypass deadtime */
    MP_UPDATE_CFG = EBM_BIT(0) | EBM_BIT(2);
    MP_GEN0_TSTMP_A = 1000u;
    MP_T0_CFG1 = (1u << 3) | 2u; /* increase, free run */
    ebm_memw();

    delay_us(45000u);
    int s1 = capture_servo_cycles(12u, &out->servo_1000);

    MP_GEN0_TSTMP_A = 1500u;
    ebm_memw();
    delay_us(45000u);
    int s2 = capture_servo_cycles(12u, &out->servo_1500);

    MP_GEN0_TSTMP_A = 2000u;
    ebm_memw();
    delay_us(45000u);
    int s3 = capture_servo_cycles(12u, &out->servo_2000);

    /* 2. 20 kHz Complementary H-Bridge PWM with Hardware Dead-Time RED=1.0 us, FED=1.0 us.
     * Hard-reset MCPWM0 cleanly between frequency regimes so TIMER0_PRESCALE & shadow dividers
     * reload deterministically from hardware reset (TRM: TIMER0_PRESCALE only reloads on stop/reset).
     * PLL_F160M / 8 = 20 MHz PWM_clk (50 ns/tick), Timer0 / 1 = 20 MHz PT_clk,
     * Period = 1000 ticks = 50.000 us = 20.000 kHz, TSTMP_A = 500 (50% duty = 25.000 us).
     * Active-High Complementary: A_OUTBYPASS=0, B_OUTBYPASS=0, RED/FED_INSEL=0 (Gen0A),
     * RED_OUTINVERT=0, FED_OUTINVERT=1 (BIT(14)), DT0_CLK_SEL=0 (20 MHz PWM_clk).
     * RED = 20 ticks (1.000 us -> write 19), FED = 20 ticks (1.000 us -> write 19). */
    EBM_REG(0x600c0020u) |= EBM_BIT(17);
    ebm_memw();
    EBM_REG(0x600c0020u) &= ~EBM_BIT(17);
    ebm_memw();
    MP_CAP_TIMER_CFG = EBM_BIT(0);
    MP_CLK_CFG = 7u; /* 160 / 8 = 20 MHz */
    MP_T0_CFG0 = 0u | ((1000u - 1u) << 8);
    MP_OP_TSEL = 0u;
    MP_GEN0_STMP_CFG = 0u;
    MP_GEN0_CFG0 = 0u;
    MP_GEN0_FORCE = 0u;
    MP_GEN0_TSTMP_A = 500u;
    MP_GEN0_A = (2u << 0) | (1u << 4);
    MP_DT0_CFG = EBM_BIT(14); /* AHC: RED non-inv on A, FED inv on B, 20 MHz DT clk, immediate upd */
    MP_DT0_RED = 20u - 1u;
    MP_DT0_FED = 20u - 1u;
    MP_UPDATE_CFG = EBM_BIT(0) | EBM_BIT(2);
    MP_T0_CFG1 = (1u << 3) | 2u;
    ebm_memw();
    delay_us(1000u);

    /* Capture 80 consecutive edges simultaneously across CAP0 (OUT0A) and CAP1 (OUT0B). */
    ebm_cap_ev_t log[80];
    u32 n_evs = 0u;
    MP_CAP_CH0_CFG = EBM_BIT(0) | (3u << 1);
    MP_CAP_CH1_CFG = EBM_BIT(0) | (3u << 1);
    MP_INT_CLR = EBM_BIT(27) | EBM_BIT(28);
    ebm_memw();

    u32 t0 = cycles();
    u32 hb_to = 50000u * (u32)CPU_MHZ; /* 50 ms ceiling (80 edges @ 20 kHz = ~1.0 ms) */
    while (n_evs < 80u) {
        if ((u32)(cycles() - t0) > hb_to) break;
        u32 raw = MP_INT_RAW;
        if (raw & (EBM_BIT(27) | EBM_BIT(28))) {
            u32 st = MP_CAP_STATUS;
            if ((raw & EBM_BIT(27)) && (raw & EBM_BIT(28))) {
                u32 v0 = MP_CAP_CH0_VAL, v1 = MP_CAP_CH1_VAL;
                MP_INT_CLR = EBM_BIT(27) | EBM_BIT(28);
                if ((i32)(v0 - v1) <= 0) {
                    log[n_evs].ts = v0; log[n_evs].ch = 0u; log[n_evs].edge = (u8)(st & 1u); n_evs++;
                    if (n_evs < 80u) {
                        log[n_evs].ts = v1; log[n_evs].ch = 1u; log[n_evs].edge = (u8)((st >> 1) & 1u); n_evs++;
                    }
                } else {
                    log[n_evs].ts = v1; log[n_evs].ch = 1u; log[n_evs].edge = (u8)((st >> 1) & 1u); n_evs++;
                    if (n_evs < 80u) {
                        log[n_evs].ts = v0; log[n_evs].ch = 0u; log[n_evs].edge = (u8)(st & 1u); n_evs++;
                    }
                }
            } else if (raw & EBM_BIT(27)) {
                u32 v0 = MP_CAP_CH0_VAL;
                MP_INT_CLR = EBM_BIT(27);
                log[n_evs].ts = v0; log[n_evs].ch = 0u; log[n_evs].edge = (u8)(st & 1u); n_evs++;
            } else {
                u32 v1 = MP_CAP_CH1_VAL;
                MP_INT_CLR = EBM_BIT(28);
                log[n_evs].ts = v1; log[n_evs].ch = 1u; log[n_evs].edge = (u8)((st >> 1) & 1u); n_evs++;
            }
        }
    }
    int hb_ok = ebm_mcpwm_analyze_hbridge_log(log, n_evs, &out->hbridge_20k);

    /* 3. Fail-closed muted negative control: freeze timer, force OUT0A=0, OUT0B=0, watch 25 ms. */
    MP_T0_CFG1 = 0u;
    MP_DT0_CFG = EBM_BIT(15) | EBM_BIT(16);
    MP_GEN0_FORCE = (1u << 6) | (1u << 8); /* CNTUFORCE A=LOW, B=LOW, immediate */
    ebm_memw();
    delay_us(100u);
    MP_INT_CLR = EBM_BIT(27) | EBM_BIT(28);
    ebm_memw();

    u32 m0 = 0u, m1 = 0u;
    u32 tm0 = cycles();
    u32 mute_cyc = 25000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - tm0) < mute_cyc) {
        u32 raw = MP_INT_RAW;
        if (raw & EBM_BIT(27)) { m0++; MP_INT_CLR = EBM_BIT(27); }
        if (raw & EBM_BIT(28)) { m1++; MP_INT_CLR = EBM_BIT(28); }
    }
    out->muted_cap0_edges = m0;
    out->muted_cap1_edges = m1;

    /* Clean shutdown + restore pads & GPIO routing. */
    MP_CAP_CH0_CFG = 0u;
    MP_CAP_CH1_CFG = 0u;
    MP_CAP_TIMER_CFG = 0u;
    ebm_gpio_out_enable(pin_a, 0);
    ebm_gpio_out_enable(pin_b, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_a) = sv_out_a;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_b) = sv_out_b;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * PWM0_CAP0_IN_SIG) = sv_in0;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * PWM0_CAP1_IN_SIG) = sv_in1;
    EBM_REG(pad_a) = sv_pad_a;
    EBM_REG(pad_b) = sv_pad_b;
    ebm_memw();

    /* Fail-closed hardware timing bounds against measured CAP_TIMER frequency (~80 MHz APB_CLK). */
    int cal_ok = (out->cap_clk_hz >= 79500000u && out->cap_clk_hz <= 80500000u);
    int sv_ok = s1 && s2 && s3 &&
                (out->servo_1000.high_mean_ticks >= 79920u && out->servo_1000.high_mean_ticks <= 80080u) &&
                (out->servo_1500.high_mean_ticks >= 119920u && out->servo_1500.high_mean_ticks <= 120080u) &&
                (out->servo_2000.high_mean_ticks >= 159920u && out->servo_2000.high_mean_ticks <= 160080u) &&
                (out->servo_1000.per_mean_ticks >= 1599200u && out->servo_1000.per_mean_ticks <= 1600800u);
    int hb_bnd = hb_ok && out->hbridge_20k.n_cycles >= 16u &&
                 (out->hbridge_20k.per_mean_ticks >= 3960u && out->hbridge_20k.per_mean_ticks <= 4040u) &&
                 (out->hbridge_20k.red_mean_ticks >= 76u && out->hbridge_20k.red_mean_ticks <= 84u) &&
                 (out->hbridge_20k.fed_mean_ticks >= 76u && out->hbridge_20k.fed_mean_ticks <= 84u) &&
                 (out->hbridge_20k.a_hi_mean_ticks >= 1912u && out->hbridge_20k.a_hi_mean_ticks <= 1928u) &&
                 (out->hbridge_20k.b_hi_mean_ticks >= 1912u && out->hbridge_20k.b_hi_mean_ticks <= 1928u);
    out->all_ok = (cal_ok && sv_ok && hb_bnd && m0 == 0u && m1 == 0u) ? 1 : 0;
    return out->all_ok;
}

#else

int ebm_mcpwm_run_suite(u32 pin_a, u32 pin_b, ebm_mcpwm_suite_t *out)
{
    (void)pin_a; (void)pin_b;
    if (out) out->all_ok = 0;
    return 0;
}

#endif
