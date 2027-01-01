/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The voltage on a pin, for a knob, a joystick, a battery or a sensor: single readings, or samples without a gap. ESP32-S3, ESP32-C3 and
 * classic ESP32. Add drivers/ebm_adc.c.
 *
 *     ebm_adc_open(4, 3);                       GPIO4, the widest range
 *     i32 mv = ebm_adc_read_mv(4, 16);          the mean of 16 readings, in millivolts
 *
 * These pins can do it: GPIO1 to 10 on the S3, GPIO0 to 4 on the C3, GPIO32 to 39 on the classic ESP32. The data sheets name more, but those
 * belong to the second converter, which is not used here. Never put more than 3.3 V on a pin. Halve a battery's voltage with two resistors.
 *
 * What each range can measure, and how far the result can be off, in millivolts by Espressif's data sheets. There they are called ATTEN0 to
 * ATTEN3, for 0, 2.5, 6 and 12 dB:
 *
 *     range             0                 1                   2                   3
 *     ESP32-S3          0 to 850, 5       0 to 1,100, 6       0 to 1,600, 10      0 to 2,900, 50
 *     ESP32-C3          0 to 750, 10      0 to 1,050, 10      0 to 1,300, 10      0 to 2,500, 35
 *     classic ESP32     100 to 950, 23    100 to 1,250, 30    150 to 1,750, 40    150 to 2,450, 60 */
#ifndef EBM_ADC_H
#define EBM_ADC_H

#include "adc_rate.h"
#include "ebm_types.h"

#if !defined(S3) && !defined(C3) && !defined(LX6)
#error "ebm_adc.h is for CHIP=s3, c3 and esp32. On other chips, something else is at these addresses"
#endif

/* Makes the pin an analog input without pulls, and switches the converter on. Each pin has a range of its own, 0 to 3. Returns 0 if this pin
 * cannot do it, or while samples without a gap are being taken. Open your pins again after ebm_rng_hw_sample() and ebm_dual_spec_capture():
 * these also use the converter, and then switch it off.
 * With nothing connected, a pin reads close to 0 while you keep sampling it: mostly 1 or 2 mV, and up to 29 mV on one S3. After a pause of 20 ms
 * it was up to 427 mV. Near 0, a filter with negative coefficients can give small negative results, unless your program limits them or you bias
 * the input. */
int ebm_adc_open(u32 pin, u32 range);

/* One reading, 0 to 4,095. It takes 7 to 8 us on the S3, 9 us on the classic ESP32 and 24 us on the C3, and twice that after another pin. -1 if
 * the pin is not open, if samples without a gap are being taken, or if the converter does not answer. */
i32 ebm_adc_read(u32 pin);

/* The mean of 1 to 65,535 readings in millivolts, or -1 as above. The chip's own factory measurements are used for that. -1 also if an S3 or
 * C3 has none. A classic ESP32 without them, from before 2018, can be off by 10%. */
i32 ebm_adc_read_mv(u32 pin, u32 times);

/* The same for a reading that you already have. */
i32 ebm_adc_to_mv(u32 pin, u32 reading);

#if defined(S3) || defined(C3)
/* Connects the chip's own weak resistor between a pin and 3.3 V, or takes it away again. So your program can see without any wire that it really
 * measures. With nothing connected to GPIO4:
 *
 *     ebm_adc_open(4, 3);
 *     ebm_adc_pull_up(4, 1); delay_us(1000);    now the top of the range: raw 4,095, which was 3,169 mV on our S3 and 2,869 mV on our C3
 *     ebm_adc_pull_up(4, 0);                    keep reading: after 1,250 samples it was back at 1 or 2 mV
 *
 * It also works while samples without a gap are being taken. Call it after ebm_adc_open() or ebm_adc_start(): both take the resistor away.
 * Returns 0 if this pin cannot do it. */
static inline int ebm_adc_pull_up(u32 pin, int on)
{
#if defined(S3)
    if (pin - 1u >= 10u) return 0;
    const u32 pad = 0x60008484u + 4u * pin, pull = EBM_BIT(27); /* an open pin belongs to the low-power part, with resistors of its own */
#else
    if (pin >= 5u) return 0;
    const u32 pad = 0x60009004u + 4u * pin, pull = EBM_BIT(8);
#endif
    EBM_REG(pad) = (EBM_REG(pad) & ~pull) | (on ? pull : 0u);
    ebm_memw();
    return 1;
}

/* Samples without a gap. DMA collects them in four blocks, in a circle, and your program fetches one after the other:
 *
 *     static ebm_adc_stream_t adc;              internal RAM, 4 KiB
 *     static i16 x[256];
 *     ebm_adc_start(&adc, 4, 3, 50000, 256);    GPIO4, widest range, 50,000 per second, in blocks of 256
 *     for (i32 got; (got = ebm_adc_next(&adc, x)) >= 0;) if (got) use(x);
 *
 * It uses channel 2 of the DMA, so a display and sound can run at the same time. One stream at a time. The classic ESP32 does not have
 * these three functions. */
#define EBM_ADC_BLOCK 256u
#define EBM_ADC_BLOCKS 4u

typedef struct {
    u32 ticks; /* the real rate is EBM_ADC_TIMER_HZ / ticks samples per second */
    /* The rest is private. */
    u32 samples, now, tag, since, patience;
    struct { volatile u32 status; u32 buffer, next; } list[EBM_ADC_BLOCKS];
    u32 raw[EBM_ADC_BLOCKS][EBM_ADC_BLOCK];
} ebm_adc_stream_t;

/* Opens the pin and starts. hz: 611 to 83,333. samples: 1 to 256 in each block. Returns the real rate, rounded to 1 Hz, or 0. */
u32 ebm_adc_start(ebm_adc_stream_t *s, u32 pin, u32 range, u32 hz, u32 samples);

/* 1: the next block is in out, each sample 0 to 4,095. 0: it is not complete yet. -1: samples are missing, and the stream has ended. So
 * never be more than two blocks late. */
i32 ebm_adc_next(ebm_adc_stream_t *s, i16 *out);

/* After this, single readings work again. */
void ebm_adc_stop(ebm_adc_stream_t *s);
#endif

#endif
