/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-SDK SAR ADC continuous DMA oscilloscope:
 * Zero-SDK Bare-Metal SAR ADC Continuous DMA Oscilloscope (APB_SARADC 0x60040000 + GDMA 0x6003f000).
 * Supports both ESP32-S3 (GPIO1 / ADC1_CH0 via RTC_IO weak pull-up/pull-down) and
 * ESP32-C3 (probes ADC1_CH0..4 via IO_MUX weak pull-up/pull-down only - zero strong output drive!). */
#include "sci_common.h"

#define SYS(x)  REG(0x600c0000u + (x))
#define ADC(x)  REG(0x60040000u + (x))
#define DMA(x)  REG(0x6003f000u + (x))
#define GPIO(x) REG(0x60004000u + (x))
#define PAD(p)  REG(0x60009004u + 4u * (p))
#define RTC(x)  REG(0x60008000u + (x))
#define ANA(x)  REG(0x6000e000u + (x))

#ifdef S3
#define SENS(x)    REG(0x60008800u + (x))
#define RTC_IO(x)  REG(0x60008400u + (x))
#define ADC_DMA_CONF  ADC(0x6c)
#define ADC_CLKM_CONF ADC(0x70)
#define DMA_CONF0     DMA(0x00)
#define DMA_CONF1     DMA(0x04)
#define DMA_INT_RAW   DMA(0x08)
#define DMA_INT_CLR   DMA(0x14)
#define DMA_LINK      DMA(0x20)
#define DMA_STATE     DMA(0x24)
#define DMA_PERI      DMA(0x48)
#define DMA_MISC      DMA(0x3c8)
#define DMA_MISC_CLK  BIT(4)
#define DMA_ERR_MASK  0x3dcu
#define CH_MASK       0xfu
#define UNIT_SHIFT    17u
#else /* C3 */
#define ADC_DMA_CONF  ADC(0x50)
#define ADC_CLKM_CONF ADC(0x54)
#define DMA_CONF0     DMA(0x70)
#define DMA_CONF1     DMA(0x74)
#define DMA_INT_RAW   DMA(0x00)
#define DMA_INT_CLR   DMA(0x0c)
#define DMA_LINK      DMA(0x80)
#define DMA_STATE     DMA(0x84)
#define DMA_PERI      DMA(0xa0)
#define DMA_MISC      DMA(0x44)
#define DMA_MISC_CLK  BIT(3)
#define DMA_ERR_MASK  0x6a4u
#define CH_MASK       0x7u
#define UNIT_SHIFT    16u
#endif

enum {
    PAD_PULL_DOWN = 0,
    PAD_PULL_UP   = 1,
    PAD_MID_DIV   = 2,
    PAD_FLOAT     = 3
};

static void adc_set_pad_state(u32 ch, u32 state) {
#ifdef S3
    /* On ESP32-S3, ADC1_CH0..9 map to GPIO1..10 (RTC_IO_TOUCH_PAD1..10 at 0x60008488 + 4*ch).
     * Keep pin strictly in analog/RTC input-disabled mode (MUX_SEL=BIT(19), FUN_IE=0),
     * modulating physical voltage solely via weak internal RUE (BIT(27)) / RDE (BIT(28)). */
    u32 pin = ch + 1u;
    GPIO(0x28) = BIT(pin);        /* GPIO_ENABLE_W1TC: never drive digitally */
    PAD(pin)   = BIT(12);         /* IO_MUX func 1, IE=0, WPU=0, WPD=0 */
    u32 v = BIT(19);              /* RTC_IO_TOUCH_PADx_MUX_SEL = 1 (analog/RTC) */
    if (state == PAD_PULL_DOWN) v |= BIT(28);
    else if (state == PAD_PULL_UP) v |= BIT(27);
    else if (state == PAD_MID_DIV) v |= BIT(27) | BIT(28);
    RTC_IO(0x88u + 4u * ch) = v;
#else
    /* On ESP32-C3, ADC1_CH0..4 map to GPIO0..4.
     * Keep output disabled and digital IE=0; modulate solely via weak IO_MUX FUN_PU/FUN_PD. */
    u32 pin = ch;
    GPIO(0x28) = BIT(pin);        /* GPIO_ENABLE_W1TC */
    u32 v = BIT(12);              /* MCU_SEL = 1 (GPIO), FUN_IE = 0 */
    if (state == PAD_PULL_DOWN) v |= BIT(7);           /* FUN_PD */
    else if (state == PAD_PULL_UP) v |= BIT(8);        /* FUN_PU */
    else if (state == PAD_MID_DIV) v |= BIT(7) | BIT(8);
    PAD(pin) = v;
#endif
}

static void adc_hw_power_on(void) {
#ifdef S3
    SYS(0x18) |= BIT(28);         /* APB_SARADC_CLK_EN */
    SYS(0x1c) |= BIT(6);          /* DMA_CLK_EN */
    SYS(0x20) |= BIT(28); SYS(0x20) &= ~BIT(28);
    SYS(0x24) |= BIT(6);  SYS(0x24) &= ~BIT(6);
    DMA_MISC  |= DMA_MISC_CLK;

    RTC(0x34)  |= BIT(22);        /* RTC_CNTL_SAR_I2C_PU */
    ANA(0x44)  &= ~BIT(18);       /* clear I2C_SAR force PD */
    ANA(0x48)  |= BIT(16);        /* set I2C_SAR force PU */
    SENS(0x104) |= BIT(30);       /* SENS_SARADC_CLK_EN */
    SENS(0x3c)  = (SENS(0x3c) & ~(3u << 29)) | (3u << 29); /* FORCE_XPD_SAR = 3 */
    SENS(0x10)  |= BIT(31);       /* SENS_SAR1_DIG_FORCE = 1 (APB digital ctrl) */
    SENS(0x0c)  |= BIT(31) | BIT(18); /* SAR1_EN_PAD_FORCE | MEAS1_START_FORCE */
#else
    SYS(0x10) |= BIT(28);         /* APB_SARADC_CLK_EN */
    SYS(0x14) |= BIT(6);          /* DMA_CLK_EN */
    /* Note: do not reset APB_SARADC aggressively before saving/re-running TSENS;
     * sensor.c re-initializes TSENS registers cleanly on every temperature() call. */
    SYS(0x1c) |= BIT(6);  SYS(0x1c) &= ~BIT(6);
    DMA_MISC  |= DMA_MISC_CLK;

    RTC(0x34)  |= BIT(22);        /* RTC_CNTL_SAR_I2C_PU */
    ANA(0x44)  &= ~BIT(18);       /* clear ANA_I2C_SAR_FORCE_PD */
    ANA(0x48)  |= BIT(16);        /* set ANA_I2C_SAR_FORCE_PU */
    RTC(0x11c)  = (RTC(0x11c) & ~(3u << 30)) | (3u << 30); /* FORCE_XPD_SAR = 3 */
#endif
    /* Stop any prior timer/DMA */
    ADC(0x04) &= ~BIT(24);
    ADC_DMA_CONF &= ~BIT(31);
    /* APB_CLK (80 MHz) / (15 + 1) = 5 MHz controller clock; timer ticks at 2.5 MHz */
    ADC_CLKM_CONF = (2u << 21) | BIT(20) | (1u << 8) | 15u;
    ADC(0x0c) = (100u << 16) | (8u << 8) | 5u; /* FSM wait: standby=100, rstb=8, xpd=5 */
    mem_barrier();
    delay_us(200);
}

static void adc_hw_power_off(void) {
    ADC(0x04) &= ~BIT(24);
    ADC_DMA_CONF &= ~BIT(31);
    ADC_DMA_CONF |= BIT(30); ADC_DMA_CONF &= ~BIT(30);
    ADC(0x00) &= ~(3u << 27);
#ifdef S3
    SENS(0x3c) &= ~(3u << 29);
#else
    RTC(0x11c) &= ~(3u << 30);
#endif
    mem_barrier();
}

typedef struct {
    u32 n_valid;
    u32 bad_ch;
    u32 bad_desc;
    u32 dma_flags;
    u32 cyc;
    u32 min_v;
    u32 max_v;
    u32 mean_x100;
    u32 var_int;
    u32 zc;
    u32 hist[8];
} AdcStats;

/* Acquire n_descs * ADC_EOF_SAMPS continuous DMA samples at 50 kS/s (TIMER_TARGET=50).
 * If toggle_step != 0, dynamically alternates PULL_DOWN / PULL_UP every 2 completed descriptors
 * to capture a genuine physical RC square/step waveform on the continuous DMA stream! */
static int adc_dma_acquire(u32 ch, u32 pad_state, u32 n_descs, int toggle_step, AdcStats *st) {
    if (!safe_temp()) halt();
    u32 *buf = sci_arena.adc.dma_words;
    u16 *s16 = sci_arena.adc.s16;
    EbmDesc *desc = sci_arena.adc.desc;
    u32 chunk_bytes = ADC_EOF_SAMPS * 4u; /* 1024 bytes per descriptor */
    u32 total_samps = n_descs * ADC_EOF_SAMPS;

    adc_set_pad_state(ch, toggle_step ? PAD_PULL_DOWN : pad_state);
    delay_us(1500); /* allow RC settling on ~45 kOhm pull resistor */

    /* Poison DMA buffer with invalid sentinel 0xdeadbeef so untouched RAM is caught immediately! */
    for (u32 i = 0; i < (n_descs + ADC_SPARE) * ADC_EOF_SAMPS; ++i) buf[i] = 0xdeadbeefu;
    for (u32 i = 0; i < n_descs + ADC_SPARE; ++i) {
        desc[i].buffer = (u32)&buf[i * ADC_EOF_SAMPS];
        desc[i].next   = (i + 1u == n_descs + ADC_SPARE) ? 0u : (u32)&desc[i + 1u];
        desc[i].status = BIT(31) | chunk_bytes;
    }
    mem_barrier();

    /* Reset & arm GDMA RX channel 0 for ADC0 (peri_sel = 8) */
    DMA_CONF0 = 13u; DMA_CONF0 = 12u;
    DMA_CONF1 = BIT(12);
    DMA_PERI  = 8u;
    DMA_INT_CLR = 0x1fffu;

    /* Configure APB_SARADC single-unit ADC1 pattern table (1 entry: ch, atten=3 = 11 dB) */
    ADC(0x04) &= ~BIT(24);      /* TIMER_EN = 0 */
    ADC_DMA_CONF &= ~BIT(31);   /* APB_ADC_TRANS = 0 */
    u32 patt_entry = ((ch & CH_MASK) << 2) | 3u; /* unit=0 (ADC1), atten=3 (11 dB) */
#ifdef S3
    ADC(0x00) = (1u << 30) | (3u << 27) | (0u << 15) | (1u << 7) | BIT(6);
    ADC(0x18) = patt_entry << 18;
    ADC(0x00) |= BIT(23); ADC(0x00) &= ~BIT(23); /* SAR1_PATT_P_CLEAR */
    ADC(0x04) = (50u << 12) | BIT(11);           /* TIMER_TARGET=50 (50 kS/s), TIMER_SEL=1 */
#else
    ADC(0x00) = (1u << 30) | (3u << 27) | (0u << 15) | (1u << 7) | BIT(6);
    ADC(0x18) = patt_entry << 18;
    ADC(0x00) |= BIT(23); ADC(0x00) &= ~BIT(23); /* SAR_PATT_P_CLEAR */
    ADC(0x04) = (50u << 12);                     /* TIMER_TARGET=50 (50 kS/s) */
#endif
    ADC_DMA_CONF = BIT(30) | ADC_EOF_SAMPS;      /* reset FSM + set EOF_NUM = 256 samples */
    ADC_DMA_CONF = ADC_EOF_SAMPS;
    mem_barrier();

    /* Start GDMA first, then ADC DMA trans, then ADC timer! */
    DMA_LINK = ((u32)desc & 0xfffffu) | BIT(22);
    ADC_DMA_CONF = BIT(31) | ADC_EOF_SAMPS;
    u32 t0 = cycles();
    ADC(0x04) |= BIT(24); /* TIMER_EN = 1 -> continuous DMA streaming begins! */

    u32 flags = 0;
    u32 done_idx = 0;
    u32 cur_state = PAD_PULL_DOWN;
    u32 timeout_cyc = CPU_MHZ * 500000u; /* 500 ms hard ceiling (expected ~82 ms for 4096 @ 50 kS/s) */

    while (done_idx < n_descs) {
        flags |= DMA_INT_RAW;
        if ((flags & DMA_ERR_MASK) || (cycles() - t0 > timeout_cyc)) break;
        if (!(desc[done_idx].status & BIT(31))) {
            done_idx++;
            if (toggle_step && (done_idx & 1u) == 0u && done_idx < n_descs) {
                cur_state = (cur_state == PAD_PULL_DOWN) ? PAD_PULL_UP : PAD_PULL_DOWN;
                adc_set_pad_state(ch, cur_state);
            }
        }
    }
    u32 elapsed = cycles() - t0;

    /* Clean stop + flush APB_SARADC FSM/FIFO so next capture never sees a stale word */
    ADC(0x04) &= ~BIT(24);
    delay_us(30);
    ADC_DMA_CONF &= ~BIT(31);
    ADC_DMA_CONF |= BIT(30);
    delay_us(10);
    ADC_DMA_CONF &= ~BIT(30);
    DMA_LINK |= BIT(21); /* INLINK_STOP */
    flags |= DMA_INT_RAW;
    mem_barrier();

    u32 bad_desc = 0;
    for (u32 i = 0; i < n_descs; ++i) {
        if ((desc[i].status & 0xd0ffffffu) != (BIT(30) | (chunk_bytes << 12) | chunk_bytes))
            bad_desc++;
    }

    st->n_valid = 0;
    st->bad_ch = 0;
    st->bad_desc = bad_desc;
    st->dma_flags = flags;
    st->cyc = elapsed;
    st->min_v = 4096u;
    st->max_v = 0u;
    st->zc = 0u;
    for (u32 b = 0; b < 8u; ++b) st->hist[b] = 0u;

    u32 sum = 0;
    for (u32 i = 0; i < total_samps; ++i) {
        u32 w = buf[i];
        u32 val  = w & 0xfffu;
        u32 rch  = (w >> 13) & CH_MASK;
        u32 unit = (w >> UNIT_SHIFT) & 1u;
        if (w == 0xdeadbeefu || unit != 0u || rch != ch) {
            st->bad_ch++;
        } else {
            st->n_valid++;
        }
        s16[i] = (u16)val;
        if (val < st->min_v) st->min_v = val;
        if (val > st->max_v) st->max_v = val;
        sum += val;
        st->hist[val >> 9]++;
    }

    u32 mean_i = sum / total_samps;
    /* mean_x100 without 64-bit div: (sum / total_samps)*100 + ((sum % total_samps)*100)/total_samps */
    st->mean_x100 = mean_i * 100u + ((sum % total_samps) * 100u) / total_samps;

    /* Exact integer variance + mean-crossing count without 64-bit division */
    u32 var_hi = 0, var_lo = 0;
    u32 zc = 0;
    for (u32 i = 0; i < total_samps; ++i) {
        u32 v = s16[i];
        u32 d = (v >= mean_i) ? (v - mean_i) : (mean_i - v);
        u32 d2 = d * d;
        u32 old = var_lo;
        var_lo += d2;
        if (var_lo < old) var_hi++;
        if (i > 0u) {
            u32 prev = s16[i - 1u];
            if ((prev <= mean_i && v > mean_i) || (prev > mean_i && v <= mean_i)) zc++;
        }
    }
    /* total_samps is a power of 2 (4096 -> shift 12, or 512 -> shift 9)! */
    u32 sh = (total_samps == 4096u) ? 12u : 9u;
    st->var_int = (var_hi << (32u - sh)) | (var_lo >> sh);
    st->zc = zc;

    return (done_idx == n_descs) && (bad_desc == 0u) && (st->bad_ch == 0u);
}

static void print_adc_stats(const char *tag, u32 ch, u32 nsamps, const AdcStats *st, int ok) {
    text("ADC_DMA tag="); text(tag);
    dec_field(" ch=", ch);
    dec_field(" n=", nsamps);
    dec_field(" valid=", st->n_valid);
    dec_field(" bad_ch=", st->bad_ch);
    dec_field(" bdesc=", st->bad_desc);
    field(" raw=", st->dma_flags);
    dec_field(" cyc=", st->cyc);
    dec_field(" min=", st->min_v);
    dec_field(" max=", st->max_v);
    dec_field(" mean_x100=", st->mean_x100);
    dec_field(" var=", st->var_int);
    dec_field(" zc=", st->zc);
    text(" hist=");
    for (u32 b = 0; b < 8u; ++b) {
        if (b) put(',');
        number(st->hist[b]);
    }
    dec_field(" ok=", (u32)ok);
    dec_field(" temp=", temperature());
    newline();
}

int sar_scope_run(void) {
    adc_hw_power_on();

    u32 chosen_ch = 0u;
#ifdef C3
    /* Safe non-invasive probe across ADC1_CH0..4 (weak pull-down vs weak pull-up only) */
    u32 best_diff = 0u;
    for (u32 ch = 0u; ch < 5u; ++ch) {
        AdcStats s_lo, s_hi;
        u32 sv_pad = PAD(ch);
        int o1 = adc_dma_acquire(ch, PAD_PULL_DOWN, 2u, 0, &s_lo);
        int o2 = adc_dma_acquire(ch, PAD_PULL_UP,   2u, 0, &s_hi);
        PAD(ch) = sv_pad;
        u32 diff = (s_hi.mean_x100 > s_lo.mean_x100) ? (s_hi.mean_x100 - s_lo.mean_x100) : 0u;
        text("ADC_PROBE ch="); number(ch);
        dec_field(" lo_x100=", s_lo.mean_x100);
        dec_field(" hi_x100=", s_hi.mean_x100);
        dec_field(" diff_x100=", diff);
        dec_field(" ok=", (u32)(o1 && o2));
        newline();
        if (o1 && o2 && diff > best_diff) {
            best_diff = diff;
            chosen_ch = ch;
        }
    }
    line("adc_chosen_ch", chosen_ch);
    u32 sv_chosen_pad = PAD(chosen_ch);
#else
    /* XIAO ESP32-S3 GPIO1 = ADC1_CH0 (A0/D0), unconnected header pin */
    chosen_ch = 0u;
    u32 sv_pad = PAD(1u), sv_rtc = RTC_IO(0x88u);
#endif

    AdcStats s_pd, s_pu, s_mid, s_step;
    int ok = 1;
    int o_pd   = adc_dma_acquire(chosen_ch, PAD_PULL_DOWN, ADC_DESCS, 0, &s_pd);
    print_adc_stats("ADC_PULL_DOWN", chosen_ch, ADC_SAMPS, &s_pd, o_pd);
    int o_pu   = adc_dma_acquire(chosen_ch, PAD_PULL_UP,   ADC_DESCS, 0, &s_pu);
    print_adc_stats("ADC_PULL_UP",   chosen_ch, ADC_SAMPS, &s_pu, o_pu);
    int o_mid  = adc_dma_acquire(chosen_ch, PAD_MID_DIV,   ADC_DESCS, 0, &s_mid);
    print_adc_stats("ADC_MID_DIV",   chosen_ch, ADC_SAMPS, &s_mid, o_mid);
    int o_step = adc_dma_acquire(chosen_ch, PAD_PULL_DOWN, ADC_DESCS, 1, &s_step);
    print_adc_stats("ADC_STEP_WAVE", chosen_ch, ADC_SAMPS, &s_step, o_step);

    /* Verify strong physical differential: PULL_UP > PULL_DOWN by >= 1500 codes,
     * MID_DIV strictly between PULL_DOWN and PULL_UP, and STEP_WAVE spans >= 1500 codes with >= 6 crossings! */
    int diff_ok = (s_pu.mean_x100 > s_pd.mean_x100 + 150000u) &&
                  (s_mid.mean_x100 > s_pd.mean_x100 + 30000u) &&
                  (s_mid.mean_x100 + 30000u < s_pu.mean_x100) &&
                  (s_step.max_v > s_step.min_v + 1500u) &&
                  (s_step.zc >= 6u);
    ok = o_pd && o_pu && o_mid && o_step && diff_ok;

    /* Stream the 4,096-sample (8 KiB = 4 EBM1 frames) physical RC step waveform over 303a:1001! */
    if (o_step) {
        sci_stream_ebm1("ADC_STEP_WAVE", (const u8 *)sci_arena.adc.s16, ADC_SAMPS * 2u);
    }

    adc_hw_power_off();
#ifdef C3
    PAD(chosen_ch) = sv_chosen_pad;
#else
    RTC_IO(0x88u) = sv_rtc;
    PAD(1u) = sv_pad;
#endif
    line("sar_scope_diff_ok", (u32)diff_ok);
    line("sar_scope_ok", (u32)ok);
    return ok;
}
