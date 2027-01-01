/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* OS-free Dual-Core APB_SARADC + GDMA (CPU0) -> Lock-Free SPSC -> PIE FFT (CPU1)
 * Live Hardware Spectrum Analyzer for ESP32-S3 (50 kS/s, ADC1_CH0 = GPIO1). */
#include "sar_adc_dma.h"
#include "ebm_spsc.h"
#include "ebm_fft.h"
#include "cpu1_rt.h"

#if !defined(EBM_HOST) && defined(S3)

#include "ebm.h"

#define ALIGN16         __attribute__((aligned(16)))
#define SYS(x)          EBM_REG(0x600c0000u + (x))
#define ADC(x)          EBM_REG(0x60040000u + (x))
#define DMA(x)          EBM_REG(0x6003f000u + (x))
#define GPIO_R(x)       EBM_REG(0x60004000u + (x))
#define PAD_R(p)        EBM_REG(0x60009004u + 4u * (p))
#define RTC_R(x)        EBM_REG(0x60008000u + (x))
#define RTC_IO_R(x)     EBM_REG(0x60008400u + (x))
#define SENS_R(x)       EBM_REG(0x60008800u + (x))
#define ANA_R(x)        EBM_REG(0x6000e000u + (x))

#define ADC_DMA_CONF    ADC(0x6cu)
#define ADC_CLKM_CONF   ADC(0x70u)
#define DMA_CONF0       DMA(0x00u)
#define DMA_CONF1       DMA(0x04u)
#define DMA_INT_RAW     DMA(0x08u)
#define DMA_INT_CLR     DMA(0x14u)
#define DMA_LINK        DMA(0x20u)
#define DMA_PERI        DMA(0x48u)
#define DMA_MISC        DMA(0x3c8u)
#define DMA_ERR_MASK    0x3dcu

#define ADC_EOF_SAMPS   256u
#define ADC_N_DESCS     16u
#define ADC_SPARE       2u
#define ADC_TOTAL_SAMPS (ADC_N_DESCS * ADC_EOF_SAMPS) /* 4096 samples = 81.92 ms @ 50 kS/s */

typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} sar_gdma_desc_t;

static u32 g_dma_words[(ADC_N_DESCS + ADC_SPARE) * ADC_EOF_SAMPS] ALIGN16;
static sar_gdma_desc_t g_dma_descs[ADC_N_DESCS + ADC_SPARE] ALIGN16;
static i16 g_ring_buf[2048] ALIGN16;
static ebm_spsc_i16_t g_ring;

/* CPU1 private working buffers (16-byte aligned for PIE SIMD) */
static i16 g_cpu1_in[1024] ALIGN16;
static i16 g_cpu1_cplx[2048] ALIGN16;
static u16 g_cpu1_mag[512] ALIGN16;

/* Shared dual-core command & completion mailbox */
static volatile u32 g_c1_ready;
static volatile u32 g_c1_cmd;          /* 0=idle, 1=run, 2=stop */
static volatile u32 g_c1_fft_n;
static volatile u32 g_c1_target_frames;
static volatile u32 g_c1_frames_done;
static volatile u32 g_c1_cyc_sum;
static volatile u32 g_c1_pass_done;

static void cpu1_fft_worker(void)
{
    /* CRITICAL: CPENABLE is per-core on Xtensa LX7 - enable PIE on CPU1! */
    ebm_fft_pie_enable();
    g_c1_ready = 1u;
    ebm_memw();

    for (;;) {
        u32 cmd = g_c1_cmd;
        if (cmd == 2u) break;
        if (cmd == 1u) {
            u32 n = g_c1_fft_n;
            u32 target = g_c1_target_frames;
            u32 done = 0u;
            u32 cyc_sum = 0u;
            while (done < target && g_c1_cmd == 1u) {
                /* Wait until N samples are available in the lock-free SPSC ring. */
                if (ebm_spsc_i16_count(&g_ring) >= n) {
                    for (u32 i = 0u; i < n; ++i) {
                        i16 s = 0;
                        (void)ebm_spsc_i16_pop(&g_ring, &s);
                        g_cpu1_in[i] = s;
                    }
                    u32 t0 = cycles();
                    (void)ebm_fft_q15_pie(g_cpu1_in, g_cpu1_cplx, n, 1);
                    cyc_sum += (cycles() - t0);
                    ebm_fft_mag_q15(g_cpu1_cplx, g_cpu1_mag, n >> 1);
                    done++;
                    ebm_memw();
                    g_c1_frames_done = done;
                    g_c1_cyc_sum = cyc_sum;
                    ebm_memw();
                }
            }
            g_c1_pass_done = 1u;
            ebm_memw();
            while (g_c1_cmd == 1u) { /* wait for CPU0 handshake */ }
            g_c1_pass_done = 0u;
            ebm_memw();
        }
    }
}

int ebm_dual_spec_start_cpu1(void)
{
    g_c1_ready = 0u;
    g_c1_cmd = 0u;
    g_c1_pass_done = 0u;
    ebm_memw();
    if (!ebm_cpu1_start(cpu1_fft_worker)) return 0;
    u32 t0 = cycles();
    while (!g_c1_ready) {
        if ((u32)(cycles() - t0) > 100000u * (u32)CPU_MHZ) {
            ebm_cpu1_stop();
            return 0;
        }
    }
    return 1;
}

void ebm_dual_spec_stop_cpu1(void)
{
    g_c1_cmd = 2u;
    ebm_memw();
    delay_us(50u);
    ebm_cpu1_stop();
}

static inline void sar_set_ch0_pull(int pull_up)
{
    /* GPIO1 = ADC1_CH0 (RTC_IO_TOUCH_PAD1 at 0x60008488).
     * Keep pad strictly in analog/RTC mode (MUX_SEL=BIT(19), FUN_IE=0), modulating solely via
     * internal weak pull-up (RUE=BIT(27)) vs weak pull-down (RDE=BIT(28)). */
    RTC_IO_R(0x88u) = EBM_BIT(19) | (pull_up ? EBM_BIT(27) : EBM_BIT(28));
}

int ebm_dual_spec_capture(u32 fft_n, u32 toggle_half_us,
                          u16 *out_mag, ebm_dual_spec_res_t *res)
{
    if (!out_mag || !res || (fft_n != 256u && fft_n != 1024u) || !g_c1_ready) return 0;
    if (!safe_temp()) halt();

    res->fft_n = fft_n;
    res->total_samples = ADC_TOTAL_SAMPS;
    res->valid_samples = 0u;
    res->bad_ch_tags = 0u;
    res->bad_descs = 0u;
    res->dma_flags = 0u;
    res->acq_cyc = 0u;
    res->spsc_overruns = 0u;
    res->cpu1_frames_done = 0u;
    res->cpu1_frames_overlapped = 0u;
    res->cpu1_fft_cyc_mean = 0u;
    res->adc_min = 4096u;
    res->adc_max = 0u;
    res->peak_bin = 0u;
    res->peak_mag = 0u;
    res->harm3_mag = 0u;
    res->harm5_mag = 0u;
    res->harm7_mag = 0u;
    res->ok = 0;

    /* Save GPIO1 pad & RTC_IO state cleanly. */
    u32 sv_pad1 = PAD_R(1u);
    u32 sv_rtc1 = RTC_IO_R(0x88u);

    /* Power on APB_SARADC + GDMA (exact verified TRM sequence). */
    SYS(0x18u) |= EBM_BIT(28);
    SYS(0x1cu) |= EBM_BIT(6);
    SYS(0x20u) |= EBM_BIT(28); SYS(0x20u) &= ~EBM_BIT(28);
    SYS(0x24u) |= EBM_BIT(6);  SYS(0x24u) &= ~EBM_BIT(6);
    DMA_MISC   |= EBM_BIT(4);

    RTC_R(0x34u)  |= EBM_BIT(22);
    ANA_R(0x44u)  &= ~EBM_BIT(18);
    ANA_R(0x48u)  |= EBM_BIT(16);
    SENS_R(0x104u) |= EBM_BIT(30);
    SENS_R(0x3cu)  = (SENS_R(0x3cu) & ~(3u << 29)) | (3u << 29); /* FORCE_XPD_SAR = 3 */
    SENS_R(0x10u) |= EBM_BIT(31);                                /* SAR1_DIG_FORCE */
    SENS_R(0x0cu) |= EBM_BIT(31) | EBM_BIT(18);

    ADC(0x04u) &= ~EBM_BIT(24);
    ADC_DMA_CONF &= ~EBM_BIT(31);
    ADC_CLKM_CONF = (2u << 21) | EBM_BIT(20) | (1u << 8) | 15u; /* 80 MHz / 16 = 5 MHz */
    ADC(0x0cu) = (100u << 16) | (8u << 8) | 5u;

    GPIO_R(0x28u) = EBM_BIT(1); /* GPIO1 output disabled */
    PAD_R(1u) = EBM_BIT(12);    /* GPIO func, IE=0, WPU=0, WPD=0 */
    sar_set_ch0_pull(0);
    ebm_memw();
    delay_us(1500u);

    /* Poison DMA buffer & build descriptor chain. */
    u32 chunk_bytes = ADC_EOF_SAMPS * 4u;
    for (u32 i = 0u; i < (ADC_N_DESCS + ADC_SPARE) * ADC_EOF_SAMPS; ++i) {
        g_dma_words[i] = 0xdeadbeefu;
    }
    for (u32 i = 0u; i < ADC_N_DESCS + ADC_SPARE; ++i) {
        g_dma_descs[i].buffer = (u32)(uptr)&g_dma_words[i * ADC_EOF_SAMPS];
        g_dma_descs[i].next   = (i + 1u == ADC_N_DESCS + ADC_SPARE)
            ? 0u : (u32)(uptr)&g_dma_descs[i + 1u];
        g_dma_descs[i].status = EBM_BIT(31) | chunk_bytes;
    }

    /* Reset SPSC ring & arm CPU1 worker BEFORE starting DMA so both cores execute concurrently! */
    (void)ebm_spsc_i16_init(&g_ring, g_ring_buf, 2048u);
    u32 target_frames = ADC_TOTAL_SAMPS / fft_n;
    g_c1_fft_n = fft_n;
    g_c1_target_frames = target_frames;
    g_c1_frames_done = 0u;
    g_c1_cyc_sum = 0u;
    g_c1_pass_done = 0u;
    ebm_memw();
    g_c1_cmd = 1u;
    ebm_memw();

    /* Arm GDMA RX CH0 (peri_sel = 8 = APB_SARADC) and APB_SARADC @ 50 kS/s (TIMER_TARGET = 50). */
    DMA_CONF0 = 13u; DMA_CONF0 = 12u;
    DMA_CONF1 = EBM_BIT(12);
    DMA_PERI  = 8u;
    DMA_INT_CLR = 0x1fffu;

    /* Pattern entry: ch=0, atten=3 (11 dB) */
    ADC(0x00u) = (1u << 30) | (3u << 27) | (0u << 15) | (1u << 7) | EBM_BIT(6);
    ADC(0x18u) = (3u << 18);
    ADC(0x00u) |= EBM_BIT(23); ADC(0x00u) &= ~EBM_BIT(23);
    ADC(0x04u) = (50u << 12) | EBM_BIT(11); /* TIMER_TARGET = 50 -> 50.000 kS/s */
    ADC_DMA_CONF = EBM_BIT(30) | ADC_EOF_SAMPS;
    ADC_DMA_CONF = ADC_EOF_SAMPS;
    ebm_memw();

    DMA_LINK = ((u32)(uptr)g_dma_descs & 0xfffffu) | EBM_BIT(22);
    ADC_DMA_CONF = EBM_BIT(31) | ADC_EOF_SAMPS;
    u32 t0 = cycles();
    ADC(0x04u) |= EBM_BIT(24); /* TIMER_EN = 1 */

    u32 half_cyc = toggle_half_us * (u32)CPU_MHZ;
    u32 next_tog = t0 + half_cyc;
    int pull_state = 0;
    u32 flags = 0u;
    u32 done_idx = 0u;
    u32 to_cyc = 500000u * (u32)CPU_MHZ; /* 500 ms ceiling (expected ~82 ms) */
    i16 push_tmp[ADC_EOF_SAMPS];

    while (done_idx < ADC_N_DESCS) {
        u32 now = cycles();
        if (toggle_half_us > 0u && (i32)(now - next_tog) >= 0) {
            pull_state ^= 1;
            sar_set_ch0_pull(pull_state);
            next_tog += half_cyc;
        }
        flags |= DMA_INT_RAW;
        if ((flags & DMA_ERR_MASK) || (u32)(now - t0) > to_cyc) break;
        if (!(g_dma_descs[done_idx].status & EBM_BIT(31))) {
            const u32 *dw = &g_dma_words[done_idx * ADC_EOF_SAMPS];
            for (u32 i = 0u; i < ADC_EOF_SAMPS; ++i) {
                if (toggle_half_us > 0u && (i & 31u) == 0u && (i32)(cycles() - next_tog) >= 0) {
                    pull_state ^= 1;
                    sar_set_ch0_pull(pull_state);
                    next_tog += half_cyc;
                }
                u32 w = dw[i];
                u32 val  = w & 0xfffu;
                u32 rch  = (w >> 13) & 0xfu;
                u32 unit = (w >> 17) & 1u;
                if (w == 0xdeadbeefu || unit != 0u || rch != 0u) {
                    res->bad_ch_tags++;
                } else {
                    res->valid_samples++;
                }
                if (val < res->adc_min) res->adc_min = val;
                if (val > res->adc_max) res->adc_max = val;
                /* Map 12-bit code [0..4095] -> centered Q15 [-16384..+16376] */
                push_tmp[i] = (i16)(((i32)val - 2048) << 3);
            }
            (void)ebm_spsc_i16_push_many(&g_ring, push_tmp, ADC_EOF_SAMPS);
            done_idx++;
        }
    }
    res->acq_cyc = cycles() - t0;
    /* Record how many FFT frames CPU1 ALREADY finished while CPU0 was acquiring! */
    res->cpu1_frames_overlapped = g_c1_frames_done;

    /* Clean stop ADC & GDMA. */
    ADC(0x04u) &= ~EBM_BIT(24);
    delay_us(30u);
    ADC_DMA_CONF &= ~EBM_BIT(31);
    ADC_DMA_CONF |= EBM_BIT(30);
    delay_us(10u);
    ADC_DMA_CONF &= ~EBM_BIT(30);
    DMA_LINK |= EBM_BIT(21);
    flags |= DMA_INT_RAW;
    ADC(0x00u) &= ~(3u << 27);
    SENS_R(0x3cu) &= ~(3u << 29);

    /* Restore GPIO1 pad & RTC_IO cleanly. */
    RTC_IO_R(0x88u) = sv_rtc1;
    PAD_R(1u) = sv_pad1;
    ebm_memw();

    /* Wait for CPU1 to finish final frame(s) from the SPSC ring. */
    u32 w0 = cycles();
    while (!g_c1_pass_done) {
        if ((u32)(cycles() - w0) > 100000u * (u32)CPU_MHZ) break;
    }
    u32 frames_done = g_c1_frames_done;
    u32 cyc_sum = g_c1_cyc_sum;
    g_c1_cmd = 0u;
    ebm_memw();
    w0 = cycles();
    while (g_c1_pass_done != 0u) {
        if ((u32)(cycles() - w0) > 20000u * (u32)CPU_MHZ) break;
    }

    for (u32 i = 0u; i < ADC_N_DESCS; ++i) {
        if ((g_dma_descs[i].status & 0xd0ffffffu) != (EBM_BIT(30) | (chunk_bytes << 12) | chunk_bytes)) {
            res->bad_descs++;
        }
    }

    u32 n_half = fft_n >> 1;
    for (u32 i = 0u; i < n_half; ++i) out_mag[i] = g_cpu1_mag[i];

    res->dma_flags = flags;
    res->spsc_overruns = g_ring.overruns;
    res->cpu1_frames_done = frames_done;
    res->cpu1_fft_cyc_mean = (frames_done > 0u) ? (cyc_sum / frames_done) : 0u;

    /* Peak bin above DC/Hann-mainlobe (bins 3..n_half-1). */
    u16 pk = 0u;
    res->peak_bin = ebm_fft_peak_bin(out_mag, 3u, n_half, &pk);
    res->peak_mag = pk;

    /* Odd harmonics of fundamental peak_bin (3f, 5f, 7f). */
    u32 f1 = res->peak_bin;
    if (3u * f1 < n_half) res->harm3_mag = out_mag[3u * f1];
    if (5u * f1 < n_half) res->harm5_mag = out_mag[5u * f1];
    if (7u * f1 < n_half) res->harm7_mag = out_mag[7u * f1];

    res->ok = (done_idx == ADC_N_DESCS && res->bad_descs == 0u && res->bad_ch_tags == 0u &&
               res->spsc_overruns == 0u && frames_done == target_frames) ? 1 : 0;
    return res->ok;
}

#else

int ebm_dual_spec_start_cpu1(void) { return 0; }
void ebm_dual_spec_stop_cpu1(void) {}
int ebm_dual_spec_capture(u32 fft_n, u32 toggle_half_us, u16 *out_mag, ebm_dual_spec_res_t *res)
{
    (void)fft_n; (void)toggle_half_us; (void)out_mag;
    if (res) res->ok = 0;
    return 0;
}

#endif
