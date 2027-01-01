/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* OS-free Dual-Core APB_SARADC + GDMA (CPU0) -> Lock-Free SPSC -> PIE FFT (CPU1)
 * Live Hardware Spectrum Analyzer for ESP32-S3 (50 kS/s, ADC1_CH0 = GPIO1 weak pull modulation). */
#ifndef EBM_SAR_ADC_DMA_H
#define EBM_SAR_ADC_DMA_H

#include "ebm_types.h"

typedef struct {
    u32 fft_n;
    u32 total_samples;
    u32 valid_samples;
    u32 bad_ch_tags;
    u32 bad_descs;
    u32 dma_flags;
    u32 acq_cyc;
    u32 spsc_overruns;
    u32 cpu1_frames_done;
    u32 cpu1_frames_overlapped; /* frames CPU1 already completed BEFORE CPU0 finished last DMA desc */
    u32 cpu1_fft_cyc_mean;
    u32 adc_min;
    u32 adc_max;
    u32 peak_bin;
    u32 peak_mag;
    u32 harm3_mag;
    u32 harm5_mag;
    u32 harm7_mag;
    int ok;
} ebm_dual_spec_res_t;

/* Start persistent CPU1 PIE FFT worker, run one 50 kS/s live hardware capture (4096 samples)
 * with either toggle_half_us > 0 (physical weak pull-up/pull-down square wave at 1/(2*half_us))
 * or toggle_half_us == 0 (steady weak PULL_DOWN quiet negative control), and copy the final
 * CPU1-computed magnitude spectrum (fft_n/2 bins) into out_mag[]. */
int ebm_dual_spec_start_cpu1(void);
void ebm_dual_spec_stop_cpu1(void);

int ebm_dual_spec_capture(u32 fft_n, u32 toggle_half_us,
                          u16 *out_mag, ebm_dual_spec_res_t *res);

#endif
