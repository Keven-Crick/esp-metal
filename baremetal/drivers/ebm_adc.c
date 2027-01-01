/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2018-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* ADC1 of ESP32-S3, ESP32-C3 and classic ESP32.
 *
 * From readings to millivolts as ESP-IDF does it, rewritten for this project, so this file is only under that project's licence. From its
 * components folder:
 *   efuse/esp32s3/esp_efuse_rtc_calib.c, efuse/esp32c3/esp_efuse_rtc_calib.c, and the tables of eFuses next to them
 *   esp_adc/adc_cali_curve_fitting.c, esp_adc/esp32s3/curve_fitting_coefficients.c, esp_adc/esp32c3/curve_fitting_coefficients.c
 *   esp_adc/esp32/adc_cali_line_fitting.c */
#include "ebm_adc.h"
#include "gpio_hal.h"

#define NONE 0xffffffffu

static u8 range_of[10]; /* of each channel, plus 1. 0: not open */
static u32 last = NONE; /* the channel of the last reading */

/* The channel of a pin, or NONE. */
static u32 channel_of(u32 pin)
{
#if defined(S3)
    return pin - 1u < 10u ? pin - 1u : NONE;
#elif defined(C3)
    return pin < 5u ? pin : NONE;
#else
    return pin - 32u < 8u ? (pin - 32u) ^ 4u : NONE; /* GPIO36 to 39 are 0 to 3, GPIO32 to 35 are 4 to 7 */
#endif
}

/* ---- What the factory has measured ---- */

#if defined(S3) || defined(C3)
#if defined(S3)
#define FUSES 0x6000705cu
#else
#define FUSES 0x6000885cu
#endif

/* Some bits of block 2 of the eFuses. */
static u32 fuse(u32 bit, u32 count)
{
    const u32 at = FUSES + bit / 32u * 4u, shift = bit % 32u;
    u32 value = EBM_REG(at) >> shift;
    if (shift + count > 32u) value |= EBM_REG(at + 4u) << (32u - shift);
    return value & ((1u << count) - 1u);
}

static int measured(void)
{
    return fuse(128u, 2u) == 1u;
}

/* The converter subtracts this from every reading, so that 0 V gives 0. It is different for each range. */
static u32 start_value(u32 range)
{
    if (!measured()) return 0u;
#if defined(S3)
    u32 value = 1850u + fuse(149u, 8u);
    if (range > 0u) value += 90u + fuse(157u, 6u);
    if (range > 1u) value += fuse(163u, 6u);
    if (range > 2u) value += 70u + fuse(169u, 6u);
    return value;
#else
    return 1000u + fuse(148u + 10u * range, 10u);
#endif
}

/* Millivolts per reading, times 65,536: the factory has noted the reading for one voltage in each range. */
static u32 slope(u32 range)
{
#if defined(S3)
    u32 reading = 900u + fuse(225u, 8u);
    if (range < 3u) reading += 800u + fuse(217u, 8u);
    if (range < 2u) reading += 700u + fuse(209u, 8u);
    if (range < 1u) reading += 800u + fuse(201u, 8u);
    return (850u << 16) / reading;
#else
    static const u16 mv[4] = { 400u, 550u, 750u, 1370u };
    const u32 note = fuse(188u + 10u * range, 10u), size = note & 511u;
    return ((u32)mv[range] << 16) / (note & 512u ? 2000u - size : 2000u + size);
#endif
}

/* The line through that point is not straight. How far it is off, in 1/16 mV: a polynomial in mV / 4,096, lowest power first. */
static const i32 bend[4][5] = {
#if defined(S3)
    { -45, -333, 2630, 0, 0 }, { -48, -324, 2721, 0, 0 }, { -37, -968, 5594, 0, 0 }, { -10, -4223, 34840, -77812, 60866 }
#else
    { -4, -48, 2937, 0, 0 }, { 7, -5, 2367, 0, 0 }, { -16, -637, 4021, 0, 0 }, { -24, -1498, 9567, -19787, 18936 }
#endif
};

/* reading: times 16. */
static i32 millivolts(u32 range, u32 reading)
{
    if (!measured()) return -1;
    const i32 line = (i32)(reading * slope(range) >> 16); /* 1/16 mV */
    i32 off = 0;
    for (u32 i = 5u; i-- > 0u;) off = off * (line / 16) / 4096 + bend[range][i];
    const i32 mv = (line - off + 8) / 16;
    return mv > 0 ? mv : 0;
}
#else

/* Above a reading of 2,880, the widest range is not straight any more. Millivolts at every 64 from there on, for a reference voltage of
 * 1,000 and of 1,200 mV. */
static const u16 low[20] = { 2240, 2297, 2352, 2405, 2457, 2512, 2564, 2616, 2664, 2709,
                             2754, 2795, 2832, 2868, 2903, 2937, 2969, 3000, 3030, 3060 };
static const u16 high[20] = { 2667, 2706, 2745, 2780, 2813, 2844, 2873, 2901, 2928, 2956,
                              2982, 3006, 3032, 3059, 3084, 3110, 3135, 3160, 3184, 3209 };

/* reading: times 16. */
static i32 millivolts(u32 range, u32 reading)
{
    static const u32 gain[4] = { 57431u, 76236u, 105481u, 196602u };
    static const u8 offset[4] = { 75u, 78u, 107u, 142u };
    const u32 note = EBM_REG(0x3ff5a010u) >> 8 & 31u; /* the chip's reference voltage, in steps of 7 mV from 1,100. 0 in old chips */
    const i32 reference = 1100 + 7 * (note & 16u ? -(i32)(note & 15u) : (i32)note);
    i32 mv = (i32)((reading * ((u32)reference * gain[range] >> 12) >> 16) + 16u * offset[range]); /* 1/16 mV */
    if (range == 3u && reading >= 2880u * 16u) {
        const i32 i = (i32)((reading - 2880u * 16u) / 1024u), y = (i32)((reading - 2880u * 16u) % 1024u);
        const i32 a = low[i] * (1024 - y) + low[i + 1] * y, b = high[i] * (1024 - y) + high[i + 1] * y;
        const i32 curve = (a * (1200 - reference) + b * (reference - 1000)) / 12800;
        mv = i ? curve : (mv * (1024 - y) + curve * y) / 1024; /* from the line to the curve */
    }
    return (mv + 8) / 16;
}
#endif

/* ---- Single readings ---- */

#if defined(S3) || defined(C3)
static ebm_adc_stream_t *running;
static u16 start_of[10]; /* the start value of each channel */
static u32 loaded;       /* the one that the converter has */

static void load(u32 value)
{
    if (value == loaded) return;
    (void)analog_bus(EBM_BIT(24) | (value & 255u) << 16 | 0x69u);
    (void)analog_bus(EBM_BIT(24) | ((analog_bus(1u << 8 | 0x69u) & 0xf0u) | value >> 8) << 16 | 1u << 8 | 0x69u);
    loaded = value;
}
#else
#define running 0
#endif

/* Power, clock, and conversions that the program starts one by one. */
static void switch_on(void)
{
#if defined(S3)
    EBM_REG(0x60008034u) |= EBM_BIT(22);               /* the bus to the analog part */
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(31) | EBM_BIT(30); /* clock of the low-power pins and of the converter */
    EBM_REG(0x6000883cu) |= EBM_BIT(31) | 3u << 29;
    EBM_REG(0x60008810u) &= ~EBM_BIT(31);
    EBM_REG(0x60008800u) = (EBM_REG(0x60008800u) & ~(EBM_BIT(28) | 0xffu)) | EBM_BIT(18) | 2u;
#elif defined(C3)
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(28);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x6000811cu) |= 3u << 30;
    EBM_REG(0x60040054u) = 2u << 21 | EBM_BIT(20) | 15u; /* a sixteenth of the bus clock */
    EBM_REG(0x60040000u) |= 3u << 27 | EBM_BIT(6);
    EBM_REG(0x6004000cu) = 100u << 16 | 8u << 8 | 5u;
#else
    EBM_REG(0x3ff48858u) |= EBM_BIT(27) | EBM_BIT(26); /* no Hall sensor */
    EBM_REG(0x3ff48478u) &= ~EBM_BIT(31);
    EBM_REG(0x3ff488a0u) &= ~15u;                      /* or each reading would disturb the DAC */
    EBM_REG(0x3ff48808u) = 1u << 16 | 1u;              /* no amplifier */
    EBM_REG(0x3ff48810u) &= ~0xfffu;
    EBM_REG(0x3ff4880cu) = (EBM_REG(0x3ff4880cu) & ~(15u << 16 | 0xffffu)) | 3u << 18 | 2u << 16 | 1u;
    EBM_REG(0x3ff4882cu) |= EBM_BIT(10) | 3u;
    EBM_REG(0x3ff48800u) = (EBM_REG(0x3ff48800u) & ~(EBM_BIT(27) | 3u << 16 | 0xffu)) | EBM_BIT(28) | EBM_BIT(18) | 3u << 16 | 2u;
#endif
    ebm_memw();
}

int ebm_adc_open(u32 pin, u32 range)
{
    const u32 c = channel_of(pin);
    if (c == NONE || range > 3u || running) return 0;
    ebm_gpio_out_enable(pin, 0);
    switch_on();
#if defined(S3) || defined(C3)
    loaded = adc_start_value(); /* also takes away voltages inside the chip that other firmware may have connected */
    start_of[c] = (u16)start_value(range);
    EBM_REG(0x60009004u + 4u * pin) = EBM_IOMUX_GPIO_FN;
#if defined(S3)
    EBM_REG(0x60008484u + 4u * pin) = EBM_BIT(19);
    EBM_REG(0x60008814u) = (EBM_REG(0x60008814u) & ~(3u << 2u * c)) | range << 2u * c;
#endif
#else
    if (c < 4u) EBM_REG(0x3ff4847cu) = (EBM_REG(0x3ff4847cu) & ~EBM_BIT(19u - 5u * c)) | EBM_BIT(27u - c);
    else if (c == 4u) EBM_REG(0x3ff4848cu) = (EBM_REG(0x3ff4848cu) & ~(EBM_BIT(5) | EBM_BIT(19) | EBM_BIT(22) | EBM_BIT(23))) | EBM_BIT(17);
    else if (c == 5u) EBM_REG(0x3ff4848cu) = (EBM_REG(0x3ff4848cu) & ~(EBM_BIT(11) | EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28))) | EBM_BIT(18);
    else EBM_REG(0x3ff48480u) = (EBM_REG(0x3ff48480u) & ~EBM_BIT(23u - 5u * (c - 6u))) | EBM_BIT(29u - (c - 6u));
    EBM_REG(0x3ff48834u) = (EBM_REG(0x3ff48834u) & ~(3u << 2u * c)) | range << 2u * c;
#endif
    ebm_memw();
    delay_us(1500u);
    range_of[c] = (u8)(range + 1u);
    last = NONE;
    return 1;
}

#if defined(S3)
#define START EBM_REG(0x6000880cu)
#define STATE EBM_REG(0x60008840u)
#elif defined(LX6)
#define START EBM_REG(0x3ff48854u)
#define STATE EBM_REG(0x3ff4883cu)
#endif

/* One conversion, or -1 after 2 ms. */
static i32 convert(u32 c)
{
    const u32 begin = cycles(), limit = CPU_MHZ * 2000u;
#if defined(C3)
    const u32 settings = EBM_BIT(31) | c << 25 | (range_of[c] - 1u) << 23;
    EBM_REG(0x6004004cu) = EBM_BIT(31);
    EBM_REG(0x60040020u) = settings;
    ebm_memw();
    delay_us(1u); /* the converter has to see its start signal low for three cycles of 0.2 us */
    EBM_REG(0x60040020u) = settings | EBM_BIT(29);
    while (!(EBM_REG(0x60040044u) & EBM_BIT(31))) if (cycles() - begin > limit) return -1;
    const u32 reading = EBM_REG(0x6004002cu) & 0xfffu;
    EBM_REG(0x60040020u) = settings;
    return (i32)reading;
#else
    const u32 settings = EBM_BIT(31) | 1u << (19u + c) | EBM_BIT(18);
    while (STATE >> 22 & 255u) if (cycles() - begin > limit) return -1; /* still busy with the one before */
    START = settings;
    ebm_memw();
    START = settings | EBM_BIT(17);
    while (!(START & EBM_BIT(16))) if (cycles() - begin > limit) return -1;
    return (i32)(START & 0xfffu);
#endif
}

i32 ebm_adc_read(u32 pin)
{
    const u32 c = channel_of(pin);
    if (c == NONE || !range_of[c] || running) return -1;
#if defined(S3) || defined(C3)
    load(start_of[c]);
#endif
    if (c != last) (void)convert(c); /* the first one still has some of the charge from the pin before */
    last = c;
    return convert(c);
}

i32 ebm_adc_read_mv(u32 pin, u32 times)
{
    u32 sum = 0u;
    if (times - 1u >= 65535u) return -1;
    for (u32 i = 0u; i < times; ++i) {
        const i32 reading = ebm_adc_read(pin);
        if (reading < 0) return -1;
        sum += (u32)reading;
    }
    return millivolts(range_of[channel_of(pin)] - 1u, sum * 16u / times);
}

i32 ebm_adc_to_mv(u32 pin, u32 reading)
{
    const u32 c = channel_of(pin);
    return c == NONE || !range_of[c] || reading > 4095u ? -1 : millivolts(range_of[c] - 1u, reading * 16u);
}

/* ---- Samples without a gap ---- */

#if defined(S3) || defined(C3)
#define ADC(x) EBM_REG(0x60040000u + (x))
#define DMA(x) EBM_REG(0x6003f000u + (x))
#if defined(S3)
#define CLOCK1     EBM_REG(0x600c001cu)
#define RESET1     EBM_REG(0x600c0024u)
#define DMA_CLOCK  DMA(0x3c8u)
#define DMA_GATE   EBM_BIT(4)
#define DMA_CONF0  DMA(0x180u)
#define DMA_CONF1  DMA(0x184u)
#define DMA_RAW    DMA(0x188u)
#define DMA_CLEAR  DMA(0x194u)
#define DMA_LINK   DMA(0x1a0u)
#define DMA_FROM   DMA(0x1c8u)
#define DMA_ERRORS 0x3dcu
#define ADC_DMA    ADC(0x6cu)
#define ADC_CLOCK  ADC(0x70u)
#define TAG        0x3e000u /* the channel and the number of the converter, in each word from the DMA */
#else
#define CLOCK1     EBM_REG(0x600c0014u)
#define RESET1     EBM_REG(0x600c001cu)
#define DMA_CLOCK  DMA(0x44u)
#define DMA_GATE   EBM_BIT(3)
#define DMA_CONF0  DMA(0x1f0u)
#define DMA_CONF1  DMA(0x1f4u)
#define DMA_RAW    DMA(0x20u)
#define DMA_CLEAR  DMA(0x2cu)
#define DMA_LINK   DMA(0x200u)
#define DMA_FROM   DMA(0x220u)
#define DMA_ERRORS 0x6a4u
#define ADC_DMA    ADC(0x50u)
#define ADC_CLOCK  ADC(0x54u)
#define TAG        0x1e000u
#endif
#define OWNED EBM_BIT(31)  /* this block belongs to the DMA */
#define STALE 0xffffffffu  /* has the wrong tag, so a word that the DMA left out is noticed */
#define TICK_HZ (CPU_MHZ == 40 ? EBM_ADC_TIMER_HZ / 2u : EBM_ADC_TIMER_HZ)

u32 ebm_adc_start(ebm_adc_stream_t *s, u32 pin, u32 range, u32 hz, u32 samples)
{
    const u32 ticks = hz ? (TICK_HZ + hz / 2u) / hz : 0u;
    if (!s || ticks < EBM_ADC_MIN_TICKS || ticks > 4095u || samples - 1u >= EBM_ADC_BLOCK || !ebm_adc_open(pin, range)) return 0u;
    const u32 c = channel_of(pin);
    load(start_of[c]);
    s->ticks = TICK_HZ == EBM_ADC_TIMER_HZ ? ticks : 2u * ticks;
    s->samples = samples;
    s->now = 0u;
    s->tag = c << 13;
    s->patience = 2u * samples * ticks * (CPU_MHZ * 1000000u / TICK_HZ) + CPU_MHZ * 1000u;
    for (u32 b = 0u; b < EBM_ADC_BLOCKS; ++b) {
        for (u32 i = 0u; i < samples; ++i) s->raw[b][i] = STALE;
        s->list[b].buffer = (u32)(uptr)s->raw[b];
        s->list[b].next = (u32)(uptr)&s->list[(b + 1u) % EBM_ADC_BLOCKS];
        s->list[b].status = OWNED | 4u * samples;
    }

    /* The DMA unit is not reset as a whole: a display or sound may be using it. */
    CLOCK1 |= EBM_BIT(6);
    RESET1 &= ~EBM_BIT(6);
    DMA_CLOCK |= DMA_GATE;
#if defined(S3)
    EBM_REG(0x600c0018u) |= EBM_BIT(28);
    EBM_REG(0x600c0020u) |= EBM_BIT(28);
    EBM_REG(0x600c0020u) &= ~EBM_BIT(28);
    EBM_REG(0x60008810u) |= EBM_BIT(31); /* its own timer starts the conversions now */
    START = EBM_BIT(31) | EBM_BIT(18);
#else
    ADC(0x20u) = 0u;
#endif
    ADC(0x04u) &= ~EBM_BIT(24);
    ADC_DMA &= ~EBM_BIT(31);
    ADC_CLOCK = 2u << 21 | EBM_BIT(20) | 1u << 8 | 15u;
    ADC(0x0cu) = 100u << 16 | 8u << 8 | 5u;

    DMA_CONF0 = 13u;
    DMA_CONF0 = 12u;
    DMA_CONF1 = EBM_BIT(12); /* rather stop than write into a block that the program has not fetched */
    DMA_FROM = 8u;
    DMA_CLEAR = DMA_ERRORS | 3u;

    ADC(0x00u) = 1u << 30 | 3u << 27 | 1u << 7 | EBM_BIT(6);
    ADC(0x18u) = (c << 2 | range) << 18;
    ADC(0x00u) |= EBM_BIT(23);
    ADC(0x00u) &= ~EBM_BIT(23);
#if defined(S3)
    ADC(0x04u) = ticks << 12 | EBM_BIT(11);
#else
    ADC(0x04u) = ticks << 12;
#endif
    ADC_DMA = EBM_BIT(30) | samples;
#if defined(C3)
    /* The count of samples may still be from the last time. No reset clears it, only a limit that is equal to it, so go through all. */
    for (u32 i = 0u; i <= EBM_ADC_BLOCK + 1u; ++i) ADC_DMA = i;
#endif
    ADC_DMA = samples;
    ebm_memw();
    DMA_LINK = ((u32)(uptr)s->list & 0xfffffu) | EBM_BIT(22);
    ADC_DMA = EBM_BIT(31) | samples;
    ADC(0x04u) |= EBM_BIT(24);
    s->since = cycles();
    running = s;
    return (TICK_HZ + ticks / 2u) / ticks;
}

i32 ebm_adc_next(ebm_adc_stream_t *s, i16 *out)
{
    if (!s || s != running) return -1;
    const u32 b = s->now, status = s->list[b].status, size = 4u * s->samples, now = cycles();
    u32 wrong = DMA_RAW & DMA_ERRORS; /* after the status, so that samples lost in this block have shown up */
    if (!wrong && (status & OWNED)) {
        if (now - s->since < s->patience) return 0;
        wrong = 1u;
    }
    ebm_memw();
    wrong |= (status & 0xd0ffffffu) ^ (EBM_BIT(30) | size << 12 | size); /* exactly full */
    for (u32 i = 0u; !wrong && i < s->samples; ++i) {
        const u32 word = s->raw[b][i];
        s->raw[b][i] = STALE;
        wrong = (word & TAG) ^ s->tag;
        out[i] = (i16)(word & 0xfffu);
    }
    if (wrong) {
        ebm_adc_stop(s);
        return -1;
    }
    ebm_memw();
    s->list[b].status = OWNED | size;
    s->now = (b + 1u) % EBM_ADC_BLOCKS;
    s->since = now;
    return 1;
}

void ebm_adc_stop(ebm_adc_stream_t *s)
{
    if (!s || s != running) return;
    ADC(0x04u) &= ~EBM_BIT(24);
    delay_us(30u);
    ADC_DMA &= ~EBM_BIT(31);
    ADC_DMA |= EBM_BIT(30);
    delay_us(10u);
    ADC_DMA &= ~EBM_BIT(30);
    DMA_LINK |= EBM_BIT(21);
    ADC(0x00u) &= ~(3u << 27);
    running = NULL;
    last = NONE;
    switch_on();
    delay_us(100u);
}
#endif
