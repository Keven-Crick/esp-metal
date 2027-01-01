/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-SDK hardware frequency counter & jitter meter:
 * Zero-SDK Hardware Frequency Counter & Jitter Meter.
 * - ESP32-S3: Direct TRM PCNT (0x60017000) + SYSTIMER (0x60023000, 16 MHz, 62.5 ns)
 *   + LEDC internal loopback (10 kHz, 100 kHz, 1 MHz, 4 MHz, 10 MHz + muted 0 Hz).
 * - ESP32-C3: Direct TRM SYSTIMER (16 MHz, 62.5 ns) + LEDC + GPIO edge-timestamp
 *   period, frequency, duty-cycle & jitter meter (10 kHz, 100 kHz + muted 0 Hz). */
#include "sci_common.h"

#define SYS(x)  REG(0x600c0000u + (x))
#define LED(x)  REG(0x60019000u + (x))
#define ST(x)   REG(0x60023000u + (x))
#define GPIO(x) REG(0x60004000u + (x))
#define IN(s)   REG(0x60004154u + 4u * (s))
#define OUT(p)  REG(0x60004554u + 4u * (p))
#define PAD(p)  REG(0x60009004u + 4u * (p))

enum {
    ST_HZ        = 16000000u, /* SYSTIMER fixed 16 MHz (62.5 ns/tick) */
    GATE_TICKS   = 1600000u,  /* 100 ms exact gate */
    GATE_TRIALS  = 5u,
    JITTER_EDGES = 400u
};

static void systimer_init(void) {
#ifdef S3
    SYS(0x18) |= BIT(29);
    SYS(0x20) &= ~BIT(29);
#else
    SYS(0x10) |= BIT(29);
    SYS(0x18) &= ~BIT(29);
#endif
    ST(0x00) = (ST(0x00) | BIT(31) | BIT(30)) & ~(BIT(28) | BIT(27));
    mem_barrier();
}

static inline u64 systimer_now(void) {
    ST(0x04) = BIT(30);
    while (!(ST(0x04) & BIT(29))) {}
    u32 hi = ST(0x40) & 0xfffffu;
    u32 lo = ST(0x44);
    return ((u64)hi << 32) | (u64)lo;
}

static void ledc_set(u32 div_q8, u32 res_bits, u32 enable) {
    LED(0xd0) = BIT(31) | 3u; /* CLK_EN | XTAL (40 MHz) */
    mem_barrier();
    delay_us(5);
    if (enable) {
        LED(0xa0) = BIT(23) | (div_q8 << 4) | res_bits;           /* hold timer reset */
        delay_us(2);
        LED(0xa0) = BIT(25) | (div_q8 << 4) | res_bits;           /* release reset + single PARA_UP */
        delay_us(2);
        LED(0x04) = 0u;                                           /* HPOINT = 0 */
        LED(0x08) = (1u << (res_bits - 1u)) << 4;                 /* 50% duty */
        LED(0x0c) = BIT(31) | BIT(30) | BIT(20) | BIT(10);        /* DUTY_START */
        LED(0x00) = BIT(4) | BIT(2);                              /* PARA_UP | SIG_OUT_EN */
    } else {
        LED(0x00) = BIT(4);                                       /* disable, idle low */
        LED(0xa0) |= BIT(25) | BIT(22);                           /* pause timer */
    }
    delay_us(300);
}

#ifdef S3
#define PCNT(x) REG(0x60017000u + (x))
enum { PCNT_HLIM = 30000u, FREQ_PIN = 18u, LO = 0xbc, HI = 0xb8 };

static void pcnt_init(void) {
    SYS(0x18) |= BIT(10) | BIT(11); /* PCNT | LEDC clocks */
    SYS(0x20) |= BIT(10) | BIT(11);
    SYS(0x20) &= ~(BIT(10) | BIT(11));

    PAD(FREQ_PIN) = BIT(12) | (2u << 10) | BIT(9); /* GPIO func 1, drv 2, IE */
    OUT(FREQ_PIN) = BIT(10) | 73u;                 /* LEDC_LS_SIG_OUT0_IDX */
    GPIO(0x24) = BIT(FREQ_PIN);                    /* GPIO_ENABLE_W1TS */
    IN(33) = BIT(7) | FREQ_PIN;                    /* PCNT_SIG_CH0_IN0_IDX */
    IN(35) = HI;                                   /* PCNT_CTRL_CH0_IN0_IDX */

    PCNT(0x60) = BIT(16) | BIT(1) | BIT(0);        /* CLK_EN | PAUSE_U0 | RST_U0 */
    PCNT(0x00) = BIT(12) | (1u << 18);             /* THR_H_LIM_EN | CH0_POS=INC, FILTER_EN=0 */
    PCNT(0x04) = 0u;
    PCNT(0x08) = PCNT_HLIM;                        /* CNT_H_LIM_U0 = 30000 */
    PCNT(0x48) = 0u;                               /* INT_ENA = 0 (polled INT_RAW) */
    PCNT(0x4c) = 0xfu;                             /* INT_CLR */
    mem_barrier();
}

static int pcnt_measure_freq(const char *tag, u32 nominal_hz, u32 div_q8, u32 res_bits, u32 en, u32 trials) {
    ledc_set(div_q8, res_bits, en);
    int all_ok = 1;
    for (u32 tr = 0; tr < trials; ++tr) {
        if (!safe_temp()) halt();
        /* Reset & pause PCNT unit 0 cleanly */
        PCNT(0x60) = BIT(16) | BIT(1) | BIT(0);
        PCNT(0x4c) = 0xfu;
        PCNT(0x60) = BIT(16) | BIT(1); /* release reset, keep paused */
        mem_barrier();

        u32 wraps = 0;
        u64 t0 = systimer_now();
        u32 c0 = cycles();
        PCNT(0x60) = BIT(16); /* unpause -> gate open! */

        u64 t1;
        for (;;) {
            if (PCNT(0x40) & 1u) {
                PCNT(0x4c) = 1u;
                wraps++;
            }
            t1 = systimer_now();
            if ((u32)(t1 - t0) >= GATE_TICKS) break;
        }
        PCNT(0x60) = BIT(16) | BIT(1); /* pause -> gate closed! */
        u32 c1 = cycles();
        t1 = systimer_now();
        mem_barrier();

        if (PCNT(0x40) & 1u) {
            PCNT(0x4c) = 1u;
            wraps++;
        }
        u32 rem = PCNT(0x30) & 0xffffu;
        u32 total = wraps * PCNT_HLIM + rem;
        u32 dt_st = (u32)(t1 - t0);
        u32 dt_cy = c1 - c0;

        /* Check tolerance: for muted -> exact 0; for active -> within +/- 0.1% of expected */
        int ok;
        if (!en) {
            ok = (total == 0u);
        } else {
            /* nominal_hz * 0.1s = nominal_hz / 10 */
            u32 exp = nominal_hz / 10u;
            u32 diff = (total > exp) ? (total - exp) : (exp - total);
            u32 tol = (exp / 1000u) + 5u;
            ok = (diff <= tol);
        }
        all_ok &= ok;

        text("FREQ_S3 tag="); text(tag);
        dec_field(" tr=", tr);
        dec_field(" nom_hz=", nominal_hz);
        dec_field(" st_ticks=", dt_st);
        dec_field(" cpu_cyc=", dt_cy);
        dec_field(" wraps=", wraps);
        dec_field(" rem=", rem);
        dec_field(" edges=", total);
        dec_field(" ok=", (u32)ok);
        dec_field(" temp=", temperature());
        newline();
    }
    return all_ok;
}

static int measure_jitter_gpio(const char *tag, u32 pin, u32 nominal_hz, u32 div_q8, u32 res_bits) {
    ledc_set(div_q8, res_bits, 1u);
    u32 mask = BIT(pin);
    u32 lim = CPU_MHZ * 200000u;
    u32 t_start = cycles();

    /* Sync to falling then rising edge */
    while ((GPIO(0x3c) & mask) && (cycles() - t_start < lim)) {}
    while (!(GPIO(0x3c) & mask) && (cycles() - t_start < lim)) {}

    u32 prev_c = cycles();
    u64 prev_st = systimer_now();
    u32 p_min = 0xffffffffu, p_max = 0u, p_sum = 0u;
    u32 hi_min = 0xffffffffu, hi_max = 0u, hi_sum = 0u;
    u32 st_min = 0xffffffffu, st_max = 0u, st_sum = 0u;
    u32 count = 0u;

    for (u32 k = 0; k < JITTER_EDGES; ++k) {
        while ((GPIO(0x3c) & mask)) {
            if (cycles() - t_start > lim) break;
        }
        u32 fall_c = cycles();
        while (!(GPIO(0x3c) & mask)) {
            if (cycles() - t_start > lim) break;
        }
        u32 rise_c = cycles();
        u64 rise_st = systimer_now();
        if (cycles() - t_start > lim) break;

        u32 per_c = rise_c - prev_c;
        u32 hi_c  = fall_c - prev_c;
        u32 per_st = (u32)(rise_st - prev_st);

        if (per_c < p_min) p_min = per_c;
        if (per_c > p_max) p_max = per_c;
        p_sum += per_c;

        if (hi_c < hi_min) hi_min = hi_c;
        if (hi_c > hi_max) hi_max = hi_c;
        hi_sum += hi_c;

        if (per_st < st_min) st_min = per_st;
        if (per_st > st_max) st_max = per_st;
        st_sum += per_st;

        prev_c = rise_c;
        prev_st = rise_st;
        count++;
    }
    int ok = (count == JITTER_EDGES) && (p_min > 0u) && (p_max >= p_min);
    text("JITTER tag="); text(tag);
    dec_field(" nom_hz=", nominal_hz);
    dec_field(" n=", count);
    dec_field(" cyc_min=", p_min); dec_field(" cyc_max=", p_max);
    dec_field(" cyc_span=", p_max - p_min); dec_field(" cyc_sum=", p_sum);
    dec_field(" hi_min=", hi_min); dec_field(" hi_max=", hi_max); dec_field(" hi_sum=", hi_sum);
    dec_field(" st_min=", st_min); dec_field(" st_max=", st_max); dec_field(" st_sum=", st_sum);
    dec_field(" ok=", (u32)ok);
    newline();
    return ok;
}

int freq_cnt_run(void) {
    systimer_init();
    pcnt_init();

    /* Cross-check SYSTIMER 16 MHz against 240 MHz CCOUNT over 100 ms (expect 15.000 cyc/tick) */
    u64 s0 = systimer_now();
    u32 c0 = cycles();
    u64 s1;
    do { s1 = systimer_now(); } while ((u32)(s1 - s0) < GATE_TICKS);
    u32 c1 = cycles();
    text("SYSTIMER_CAL st_ticks="); number((u32)(s1 - s0));
    dec_field(" cpu_cyc=", c1 - c0);
    dec_field(" cpu_mhz=", CPU_MHZ);
    newline();

    int ok = 1;
    /* 5 decades: 10 kHz, 100 kHz, 1 MHz, 4 MHz, 10 MHz (N=5 x 100 ms gates each) */
    ok &= pcnt_measure_freq("S3_10KHZ",   10000u,    64000u, 4u, 1u, GATE_TRIALS);
    ok &= pcnt_measure_freq("S3_100KHZ",  100000u,   25600u, 2u, 1u, GATE_TRIALS);
    ok &= pcnt_measure_freq("S3_1MHZ",    1000000u,   2560u, 2u, 1u, GATE_TRIALS);
    ok &= pcnt_measure_freq("S3_4MHZ",    4000000u,   1280u, 1u, 1u, GATE_TRIALS);
    ok &= pcnt_measure_freq("S3_10MHZ",   10000000u,   512u, 1u, 1u, GATE_TRIALS);
    /* Fail-closed negative control: muted LEDC -> exact 0 counts */
    ok &= pcnt_measure_freq("S3_MUTED",   0u,            0u, 2u, 0u, 2u);

    /* Cycle-to-cycle jitter & duty characterization at 10 kHz & 100 kHz */
    ok &= measure_jitter_gpio("S3_JIT_10K",  FREQ_PIN, 10000u,  64000u, 4u);
    ok &= measure_jitter_gpio("S3_JIT_100K", FREQ_PIN, 100000u, 25600u, 2u);

    ledc_set(0u, 2u, 0u);
    line("freq_cnt_ok", (u32)ok);
    return ok;
}

#elif defined(C3)
/* ESP32-C3 lacks PCNT: implement SYSTIMER (16 MHz, 62.5 ns) + LEDC + GPIO edge-timestamp meter.
 * Uses GPIO10 (general-purpose IO, non-flash, non-USB, non-strap, non-ADC) at weakest drive 0,
 * saving and restoring original pad/output/enable state cleanly. */
enum { FREQ_PIN = 10u };

static int c3_measure_freq(const char *tag, u32 nominal_hz, u32 div_q8, u32 res_bits, u32 en, u32 trials) {
    ledc_set(div_q8, res_bits, en);
    u32 mask = BIT(FREQ_PIN);
    int all_ok = 1;

    for (u32 tr = 0; tr < trials; ++tr) {
        if (!safe_temp()) halt();
        u32 edges = 0;
        u32 prev = GPIO(0x3c) & mask;
        u64 t0 = systimer_now();
        u32 c0 = cycles();
        u64 t1;
        /* Tight RV32IMC edge polling loop gated by 16 MHz SYSTIMER (100 ms = 1,600,000 ticks) */
        for (;;) {
            /* Poll 16 fast GPIO samples per SYSTIMER read so 100 kHz (1600 cyc/period) never misses */
            for (u32 k = 0; k < 16u; ++k) {
                u32 v = GPIO(0x3c) & mask;
                if (v && !prev) edges++;
                prev = v;
            }
            t1 = systimer_now();
            if ((u32)(t1 - t0) >= GATE_TICKS) break;
        }
        u32 c1 = cycles();
        u32 dt_st = (u32)(t1 - t0);
        u32 dt_cy = c1 - c0;

        int ok;
        if (!en) {
            ok = (edges == 0u);
        } else {
            u32 exp = nominal_hz / 10u;
            u32 diff = (edges > exp) ? (edges - exp) : (exp - edges);
            u32 tol = (exp / 500u) + 5u;
            ok = (diff <= tol);
        }
        all_ok &= ok;

        text("FREQ_C3 tag="); text(tag);
        dec_field(" tr=", tr);
        dec_field(" nom_hz=", nominal_hz);
        dec_field(" st_ticks=", dt_st);
        dec_field(" cpu_cyc=", dt_cy);
        dec_field(" edges=", edges);
        dec_field(" ok=", (u32)ok);
        dec_field(" temp=", temperature());
        newline();
    }

    if (en) {
        /* Per-edge period, duty-cycle, and jitter measurement over JITTER_EDGES cycles */
        u32 lim = CPU_MHZ * 200000u;
        u32 ts = cycles();
        while ((GPIO(0x3c) & mask) && (cycles() - ts < lim)) {}
        while (!(GPIO(0x3c) & mask) && (cycles() - ts < lim)) {}
        u32 prev_c = cycles();
        u64 prev_st = systimer_now();
        u32 p_min = 0xffffffffu, p_max = 0u, p_sum = 0u;
        u32 hi_min = 0xffffffffu, hi_max = 0u, hi_sum = 0u;
        u32 st_min = 0xffffffffu, st_max = 0u, st_sum = 0u;
        u32 count = 0u;
        for (u32 k = 0; k < JITTER_EDGES; ++k) {
            while ((GPIO(0x3c) & mask)) { if (cycles() - ts > lim) break; }
            u32 fall_c = cycles();
            while (!(GPIO(0x3c) & mask)) { if (cycles() - ts > lim) break; }
            u32 rise_c = cycles();
            u64 rise_st = systimer_now();
            if (cycles() - ts > lim) break;
            u32 per_c = rise_c - prev_c;
            u32 hi_c  = fall_c - prev_c;
            u32 per_st = (u32)(rise_st - prev_st);
            if (per_c < p_min) p_min = per_c;
            if (per_c > p_max) p_max = per_c;
            p_sum += per_c;
            if (hi_c < hi_min) hi_min = hi_c;
            if (hi_c > hi_max) hi_max = hi_c;
            hi_sum += hi_c;
            if (per_st < st_min) st_min = per_st;
            if (per_st > st_max) st_max = per_st;
            st_sum += per_st;
            prev_c = rise_c;
            prev_st = rise_st;
            count++;
        }
        int jok = (count == JITTER_EDGES) && (p_min > 0u);
        all_ok &= jok;
        text("JITTER_C3 tag="); text(tag);
        dec_field(" nom_hz=", nominal_hz);
        dec_field(" n=", count);
        dec_field(" cyc_min=", p_min); dec_field(" cyc_max=", p_max);
        dec_field(" cyc_span=", p_max - p_min); dec_field(" cyc_sum=", p_sum);
        dec_field(" hi_min=", hi_min); dec_field(" hi_max=", hi_max); dec_field(" hi_sum=", hi_sum);
        dec_field(" st_min=", st_min); dec_field(" st_max=", st_max); dec_field(" st_sum=", st_sum);
        dec_field(" ok=", (u32)jok);
        newline();
    }
    return all_ok;
}

int freq_cnt_run(void) {
    systimer_init();
    SYS(0x10) |= BIT(11);
    SYS(0x18) |= BIT(11);
    SYS(0x18) &= ~BIT(11);

    /* Save GPIO10 state */
    u32 sv_pad = PAD(FREQ_PIN), sv_out = OUT(FREQ_PIN), sv_en = GPIO(0x20) & BIT(FREQ_PIN);
    PAD(FREQ_PIN) = BIT(12) | BIT(9);       /* GPIO func 1, weakest drive 0, IE=1 */
    OUT(FREQ_PIN) = BIT(9) | 45u;           /* C3: BIT(9)=OEN_SEL (BIT(10) is OEN_INV_SEL!), LEDC_LS_SIG_OUT0=45 */
    GPIO(0x24) = BIT(FREQ_PIN);             /* GPIO_ENABLE_W1TS */

    /* Cross-check SYSTIMER 16 MHz against 160 MHz mpccr over 100 ms (expect 10.000 cyc/tick) */
    u64 s0 = systimer_now();
    u32 c0 = cycles();
    u64 s1;
    do { s1 = systimer_now(); } while ((u32)(s1 - s0) < GATE_TICKS);
    u32 c1 = cycles();
    text("SYSTIMER_CAL st_ticks="); number((u32)(s1 - s0));
    dec_field(" cpu_cyc=", c1 - c0);
    dec_field(" cpu_mhz=", CPU_MHZ);
    newline();

    int ok = 1;
    ok &= c3_measure_freq("C3_10KHZ",  10000u,  64000u, 4u, 1u, GATE_TRIALS);
    ok &= c3_measure_freq("C3_100KHZ", 100000u, 25600u, 2u, 1u, GATE_TRIALS);
    /* Fail-closed negative control: muted LEDC -> exact 0 edges */
    ok &= c3_measure_freq("C3_MUTED",  0u,          0u, 2u, 0u, 2u);

    ledc_set(0u, 2u, 0u);
    /* Restore GPIO10 cleanly */
    if (!sv_en) GPIO(0x28) = BIT(FREQ_PIN);
    OUT(FREQ_PIN) = sv_out;
    PAD(FREQ_PIN) = sv_pad;

    line("freq_cnt_ok", (u32)ok);
    return ok;
}
#endif
