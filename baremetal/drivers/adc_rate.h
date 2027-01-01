/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* How fast the sample timer may drive the ADC. ESP-IDF allows at most 83,333 samples per second on ESP32-S3, C3, C5, C6 and P4
 * (SOC_ADC_SAMPLE_FREQ_THRES_HIGH). An ESP32-S3 was still right at 27 ticks. At 26 and 25 it delivered each conversion twice, and
 * at 25 an ESP32-C3 took only every second sample. The DMA reports no error then. The classic ESP32 is different: there the CPU
 * starts each conversion. */
#ifndef EBM_ADC_RATE_H
#define EBM_ADC_RATE_H

#define EBM_ADC_TIMER_HZ  2500000u /* one tick is 0.4 us */
#define EBM_ADC_MIN_TICKS 30u      /* from one sample to the next */
#define EBM_ADC_MAX_HZ    (EBM_ADC_TIMER_HZ / EBM_ADC_MIN_TICKS)

#endif
