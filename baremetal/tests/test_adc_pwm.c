/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* drivers/ebm_adc.c and drivers/ebm_pwm.c as they are, on a model of the chip. Built once each with -DS3, -DC3 and -DLX6.
 * PWM: the model works out from the registers what reaches the pin.
 * ADC: each pin has a reading, and a wrong channel, range or start value changes it. The DMA fills its blocks while time passes, and the
 * samples are numbered. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* The types of the PC, but everything else as on the chip. */
#include "../drivers/ebm_types.h"
#undef EBM_HOST
#undef EBM_REG
#include "../core/ebm.h"
#undef REG
static volatile u32 *port(u32 address);
#define EBM_REG(address) (*port(address))
#define REG(address) (*port(address))
#include "../drivers/ebm_adc.c"
#include "../drivers/ebm_pwm.c"
#define PINS (EBM_GPIO_MAX + 1u)

/* The pin of each channel of ADC1, and some addresses. */
#if defined(LX6)
static const u8 pin_of[] = { 36u, 37u, 38u, 39u, 32u, 33u, 34u, 35u };
enum { LEDC_AT = 0x3ff59000, LEDC_SIGNAL = 71, CLOCK_AT = 0x3ff000c0, RESET_AT = 0x3ff000c4, START_AT = 0x3ff48854, STATE_AT = 0x3ff4883c,
       RANGES_AT = 0x3ff48834 };
#else
#include "../core/adc.c"
#if defined(S3)
static const u8 pin_of[] = { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u };
enum { LEDC_AT = 0x60019000, LEDC_SIGNAL = 73, CLOCK_AT = 0x600c0018, RESET_AT = 0x600c0020, START_AT = 0x6000880c, STATE_AT = 0x60008840,
       RANGES_AT = 0x60008814, REFERENCE = 4, ADC_DMA_AT = 0x6004006c, DMA_RAW_AT = 0x6003f188, DMA_LINK_AT = 0x6003f1a0, CLOCK1_AT = 0x600c001c,
       RESET1_AT = 0x600c0024, DMA_CONF1_AT = 0x6003f184, DMA_FROM_AT = 0x6003f1c8, DMA_GATE_AT = 0x6003f3c8, DMA_ON = 1 << 4, DMA_LATE = 1 << 3,
       DMA_FULL = 1 << 6 };
#else
static const u8 pin_of[] = { 0u, 1u, 2u, 3u, 4u };
enum { LEDC_AT = 0x60019000, LEDC_SIGNAL = 45, CLOCK_AT = 0x600c0010, RESET_AT = 0x600c0018, REFERENCE = 1, ADC_DMA_AT = 0x60040050,
       DMA_RAW_AT = 0x6003f020, DMA_LINK_AT = 0x6003f200, CLOCK1_AT = 0x600c0014, RESET1_AT = 0x600c001c,
       DMA_CONF1_AT = 0x6003f1f4, DMA_FROM_AT = 0x6003f220, DMA_GATE_AT = 0x6003f044, DMA_ON = 1 << 3, DMA_LATE = 1 << 5, DMA_FULL = 1 << 9 };
#endif
#endif

/* ---- Registers. What a write does shows at the next access. ---- */
#define CELLS 1024u
static struct { u32 at, value; } cells[CELLS];
static u32 now, last_at, last_value, level[2], enabled[2];
static u32 code[PINS], asked[PINS]; /* the reading that belongs to the voltage on each pin, and the range that it was opened with */
static u32 conversions, deaf;

static u32 *cell(u32 at)
{
    u32 i = at / 4u % CELLS;
    while (cells[i].at && cells[i].at != at) i = (i + 1u) % CELLS;
    cells[i].at = at;
    return &cells[i].value;
}

/* ---- LEDC ---- */
/* On S3 and C3, a channel or timer only takes its settings over with a certain bit. On the classic ESP32, a new duty takes effect at the end of
 * the period, the channel is busy for one period more, and nobody may write another one before that is over. */
static struct { u32 settings, begin, duty, busy, since; } sent[EBM_PWM_CHANNELS];
static u32 counting[4];

static void ledc(u32 at, int written)
{
    assert(*cell(CLOCK_AT) & EBM_BIT(11) && !(*cell(RESET_AT) & EBM_BIT(11)));
    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) {
        const u32 base = LEDC_AT + 20u * c;
#if defined(LX6)
        assert(!sent[c].busy || !written || (at != base + 8u && at != base + 12u));
        assert(at == LEDC_AT || *cell(LEDC_AT) >> 31); /* the clock of the registers */
        if (at == base) sent[c].settings = *cell(base), sent[c].begin = *cell(base + 4u);
        if (at == base + 12u && written && *cell(at) >> 31) sent[c].busy = 1u, sent[c].since = now;
#else
        if (at != base || !(*cell(at) & EBM_BIT(4))) continue;
        *cell(at) &= ~EBM_BIT(4);
        sent[c].settings = *cell(base);
        sent[c].begin = *cell(base + 4u);
        if (*cell(base + 12u) & EBM_BIT(31)) sent[c].duty = *cell(base + 8u);
        *cell(base + 12u) &= ~EBM_BIT(31);
        (void)written;
#endif
    }
    for (u32 t = 0u; t < 4u; ++t) {
#if defined(LX6)
        if (at == LEDC_AT + 0x140u + 8u * t) counting[t] = *cell(at);
#else
        if (at == LEDC_AT + 0xa0u + 8u * t && *cell(at) & EBM_BIT(25)) counting[t] = *cell(at);
#endif
    }
}

#if defined(LX6)
static void end_of_period(void)
{
    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) {
        const u32 timer = counting[sent[c].settings & 3u], base = LEDC_AT + 20u * c;
        const double period = (double)(1u << (timer & 31u)) * (timer >> 5 & 0x3ffffu) / 256.0 * CPU_MHZ / (CPU_MHZ == 40 ? 40.0 : 80.0);
        if (!sent[c].busy || !timer || now - sent[c].since < period) continue;
        sent[c].duty = *cell(base + 8u);
        if (now - sent[c].since < 2.001 * period) continue; /* two on a real board. A bit more here, so that the driver has to wait with some room */
        sent[c].busy = 0u;
        *cell(base + 12u) &= ~EBM_BIT(31);
    }
}
#endif

/* ---- The converter ---- */
#if defined(S3) || defined(C3)
static u32 bus[8], truth[4]; /* the registers on the analog bus, and the right start value of each range */

u32 analog_bus(u32 word)
{
    assert((word & 255u) == 0x69u && *cell(0x60008034u) & EBM_BIT(22) && *cell(0x6000e048u) & EBM_BIT(16));
    u32 *const reg = &bus[word >> 8 & 7u];
    if (word & EBM_BIT(24)) *reg = word >> 16 & 255u;
    return *reg;
}

/* Puts a number into block 2 of the eFuses. */
static void burn(u32 bit, u32 count, u32 value)
{
    for (u32 i = 0u; i < count; ++i) {
        u32 *const word = cell(FUSES + (bit + i) / 32u * 4u), one = 1u << (bit + i) % 32u;
        *word = value >> i & 1u ? *word | one : *word & ~one;
    }
}
#endif

static u32 convert_now(u32 channel, u32 range)
{
    assert(channel < sizeof pin_of);
    const u32 pin = pin_of[channel];
    ++conversions;
    u32 reading = code[pin];
    assert(!(enabled[pin / 32u] >> pin % 32u & 1u)); /* nobody drives the pin */
#if defined(S3)
    const u32 pad = *cell(0x60008484u + 4u * pin);
    if (pad & EBM_BIT(27)) reading = 4095u; /* the chip's own resistor pulls it up */
    assert((pad & ~EBM_BIT(27)) == EBM_BIT(19) && *cell(0x60009004u + 4u * pin) == EBM_BIT(12));
    assert(*cell(0x60008904u) >> 30 == 3u && *cell(0x6000883cu) >> 29 == 7u && !(*cell(0x60008810u) >> 31));
#elif defined(C3)
    const u32 pad = *cell(0x60009004u + 4u * pin);
    if (pad & EBM_BIT(8)) reading = 4095u;
    assert((pad & ~EBM_BIT(8)) == EBM_BIT(12) && *cell(0x6000811cu) >> 30 == 3u && *cell(0x60040000u) >> 27 & 3u);
#else
    static const struct { u32 reg, set, clear; } pad[8] = {
        { 0x3ff4847cu, 1u << 27, 1u << 19 }, { 0x3ff4847cu, 1u << 26, 1u << 14 }, { 0x3ff4847cu, 1u << 25, 1u << 9 }, { 0x3ff4847cu, 1u << 24, 1u << 4 },
        { 0x3ff4848cu, 1u << 17, 3u << 22 | 1u << 19 | 1u << 5 }, { 0x3ff4848cu, 1u << 18, 3u << 27 | 1u << 19 | 1u << 11 },
        { 0x3ff48480u, 1u << 29, 1u << 23 }, { 0x3ff48480u, 1u << 28, 1u << 18 } };
    assert(*cell(pad[channel].reg) & pad[channel].set && !(*cell(pad[channel].reg) & pad[channel].clear));
    assert(*cell(0x3ff48800u) & EBM_BIT(28) && !(*cell(0x3ff488a0u) & 15u) && *cell(0x3ff4880cu) >> 18 == 3u);
#endif
    assert(range == asked[pin]);
#if defined(S3) || defined(C3)
    assert(bus[7] == 0u && (bus[2] >> 4 & 7u) == REFERENCE); /* nothing connected inside, and the reference of this chip */
    reading += truth[range] - ((bus[1] & 15u) << 8 | bus[0]);
#endif
    return reading & 0xfffu;
}

/* ---- DMA ---- */
#if defined(S3) || defined(C3)
static ebm_adc_stream_t stream;
enum { FINE, WRONG_CHANNEL, SKIPPED_WORD, SHORT_BLOCK, SILENT, LOST_SAMPLE };
static u32 armed, began, filled, flags, fault, fault_block, lost;

static void dma(void)
{
    if (!armed) return;
    const u32 n = stream.samples, block = n * (*cell(0x60040004u) >> 12 & 4095u) * (CPU_MHZ * 1000000u / EBM_ADC_TIMER_HZ);
    while (now - began >= (filled + 1u) * block && !(flags & DMA_LATE)) {
        const u32 d = filled % EBM_ADC_BLOCKS, fail = filled == fault_block ? fault : FINE;
        if (fail == SILENT) return;
        assert(stream.list[d].buffer == (u32)(uptr)stream.raw[d] && stream.list[d].next == (u32)(uptr)&stream.list[(d + 1u) % EBM_ADC_BLOCKS]);
        if (!(stream.list[d].status & EBM_BIT(31))) { /* not fetched yet */
            flags |= DMA_LATE;
            return;
        }
        if (fail == LOST_SAMPLE) flags |= DMA_FULL, lost = 1u; /* and it goes on */
        assert((stream.list[d].status & 0xfffu) == 4u * n && (*cell(ADC_DMA_AT) & 0xffffu) == n);
        for (u32 i = 0u; i < n; ++i) {
            if (fail == SKIPPED_WORD && i == n - 1u) continue;
            stream.raw[d][i] = 0xfffc1000u | (*cell(0x60040018u) >> 20 & 15u) << 13 | ((filled * n + i + lost) & 0xfffu);
        }
        if (fail == WRONG_CHANNEL) stream.raw[d][n / 2u] ^= EBM_BIT(14);
        stream.list[d].status = EBM_BIT(30) | (4u * n - (fail == SHORT_BLOCK ? 4u : 0u)) << 12 | 4u * n;
        ++filled;
    }
}
#endif

static void settle(void)
{
    const u32 at = last_at;
    u32 *const v = cell(at);
    const int written = *v != last_value;
    last_at = 0u;
    last_value = *cell(0u);
    for (u32 w = 0u; w < 2u; ++w) {
        const u32 up = EBM_GPIO_BASE + (w ? 0x14u : 0x08u), down = up + 4u, on = EBM_GPIO_BASE + (w ? 0x30u : 0x24u), off = on + 4u;
        if (at == up) level[w] |= *v, *v = 0u;
        if (at == down) level[w] &= ~*v, *v = 0u;
        if (at == on) enabled[w] |= *v, *v = 0u;
        if (at == off) enabled[w] &= ~*v, *v = 0u;
    }
    if (at == RESET_AT && *v & EBM_BIT(11)) { /* forgets everything */
        for (u32 i = 0u; i < CELLS; ++i) if ((cells[i].at & 0xfffff000u) == LEDC_AT) cells[i].value = 0u;
        memset(sent, 0, sizeof sent);
        memset(counting, 0, sizeof counting);
    }
    if ((at & 0xfffff000u) == LEDC_AT) ledc(at, written);
#if defined(LX6)
    end_of_period();
#endif
#if defined(C3)
    static u32 high, since;
    if (at == 0x60040020u) {
        const u32 start = *v >> 29 & 1u;
        if (start && !high && !deaf) {
            assert(now - since >= CPU_MHZ); /* the signal was low long enough */
            *cell(0x6004002cu) = convert_now(*v >> 25 & 15u, *v >> 23 & 3u);
            *cell(0x60040044u) = EBM_BIT(31);
        }
        if (!start && high) since = now;
        high = start;
    }
    if (at == 0x6004004cu && *v) *cell(0x60040044u) &= ~*v, *v = 0u;
#else
    static u32 over; /* when the last conversion was done. After that, the converter still needs a moment */
    if (now - over >= 100u) *cell(STATE_AT) = 0u;
    if (at == START_AT && *v & EBM_BIT(17) && !(*v & EBM_BIT(16)) && !deaf) {
        assert(!*cell(STATE_AT));
        *cell(STATE_AT) = 5u << 22;
        over = now;
        u32 channel = 0u;
        while (!(*v >> (19u + channel) & 1u)) ++channel;
        assert((*v >> 19 & 0xfffu) == 1u << channel && *v >> 31 && *v & EBM_BIT(18));
        *v = (*v & 0xffff0000u) | EBM_BIT(16) | convert_now(channel, *cell(RANGES_AT) >> 2u * channel & 3u);
    }
#endif
#if defined(S3) || defined(C3)
    if (at == 0x60040004u && !armed && *v & EBM_BIT(24)) {
        assert(*cell(DMA_LINK_AT) == (((u32)(uptr)stream.list & 0xfffffu) | EBM_BIT(22)) && *cell(ADC_DMA_AT) >> 31);
        assert((*cell(0x60040018u) >> 18 & 3u) == 2u && *cell(0x60040000u) >> 27 & 3u && !(*cell(0x60040000u) & EBM_BIT(23)));
        assert(*cell(DMA_CONF1_AT) == EBM_BIT(12) && *cell(DMA_FROM_AT) == 8u && *cell(DMA_GATE_AT) & DMA_ON);
        assert(*cell(CLOCK1_AT) & EBM_BIT(6) && !(*cell(RESET1_AT) & EBM_BIT(6)));
#if defined(S3)
        assert(*cell(START_AT) == (EBM_BIT(31) | EBM_BIT(18)) && *cell(0x60008810u) >> 31); /* no single conversions */
#else
        assert(!*cell(0x60040020u));
#endif
        armed = 1u;
        began = now;
        filled = flags = lost = 0u;
    }
    if (at == 0x60040004u && !(*v & EBM_BIT(24))) armed = 0u;
    dma();
    *cell(DMA_RAW_AT) = flags | 3u;
#endif
}

static volatile u32 *port(u32 address)
{
    static u32 before;
    settle();
    now += address == before && (address & 0xfffff000u) == LEDC_AT ? 5u * CPU_MHZ : 8u; /* whoever waits for the LEDC looks again and again */
    before = last_at = address;
    last_value = *cell(address);
    return cell(address);
}

u32 cycles(void)
{
    settle();
    return now += 8u;
}

void delay_us(u32 us)
{
    settle();
    now += us * CPU_MHZ;
}

/* ---- PWM ---- */
/* What a voltmeter and a counter at the pin would say, once the last change has come. Returns 0 if nothing drives it. */
static int at_pin(u32 pin, double *hz, double *duty)
{
    delay_us(110000u);
    settle();
    const u32 route = *cell(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin), mask = EBM_GPIO_SIMPLE | (EBM_GPIO_SIMPLE - 1u);
    *hz = 0.0;
    if (!(enabled[pin / 32u] >> pin % 32u & 1u) || !(route & EBM_GPIO_OEN_SEL)) return 0;
    assert((*cell(ebm_iomux_reg_addr(pin)) & 7u << 12) == EBM_IOMUX_GPIO_FN);
#if defined(S3)
    assert(pin > 21u || !(*cell(0x60008484u + 4u * pin) & EBM_BIT(19)));
#elif defined(LX6)
    assert(pin < 32u || !(*cell(0x3ff4848cu) >> (pin - 15u) & 1u));
    assert((pin != 25u && pin != 26u) || !(*cell(0x3ff48484u + 4u * (pin - 25u)) & 3u << 17));
#endif
    if ((route & mask) == EBM_GPIO_SIMPLE) {
        *duty = level[pin / 32u] >> pin % 32u & 1u;
        return 1;
    }
    const u32 c = (route & mask) - LEDC_SIGNAL;
    assert(c < EBM_PWM_CHANNELS && sent[c].settings & EBM_BIT(2) && !sent[c].begin);
    const u32 timer = counting[sent[c].settings & 3u];
#if defined(LX6)
    assert(timer & EBM_BIT(25) && !(timer & 3u << 23) && *cell(LEDC_AT + 0x190u) == 1u);
    const double clock = CPU_MHZ == 40 ? 40e6 : 80e6, steps = (double)(1u << (timer & 31u)), divider = (timer >> 5 & 0x3ffffu) / 256.0;
#else
    assert(!(timer & 3u << 22) && *cell(LEDC_AT + 0xd0u) == (EBM_BIT(31) | 3u) && (timer & 15u) < 14u);
    const double clock = 40e6, steps = (double)(1u << (timer & 15u)), divider = (timer >> 4 & 0x3ffffu) / 256.0;
#endif
    assert(divider >= 1.0);
    *hz = clock / divider / steps;
    *duty = sent[c].duty / 16.0 / steps;
    assert(*duty <= 1.0);
    return 1;
}

static void test_pwm(void)
{
#if defined(S3)
    static const char usable_pins[] = "*******************  *           **************** "; /* GPIO0 to 48 */
#elif defined(C3)
    static const char usable_pins[] = "***********         **";                            /* GPIO0 to 21 */
#else
    static const char usable_pins[] = "* * **      ******** *** ***    **      ";          /* GPIO0 to 39 */
#endif
    const u32 a = 4u, b = 5u;
    double hz, duty;
#if defined(LX6)
    for (u32 pin = 25u; pin < 27u; ++pin) { /* the DAC was using it */
        *cell(0x3ff48484u + 4u * (pin - 25u)) = 128u << 19 | 3u << 17 | EBM_BIT(10);
        assert(ebm_pwm_start(0u, pin, 1000u) && at_pin(pin, &hz, &duty) && hz == 1000.0);
    }
#endif
    for (u32 pin = 0u; pin < 70u; ++pin) assert(!!ebm_pwm_start(0u, pin, 1000u) == (pin < sizeof usable_pins - 1u && usable_pins[pin] == '*'));
    assert(!ebm_pwm_start(EBM_PWM_CHANNELS, a, 1000u) && !ebm_pwm_start(0u, a, 9u) && !ebm_pwm_start(0u, a, 10000001u) && !ebm_pwm_start(0u, a, 0u));

    static const u32 rates[] = { 10u, 50u, 61u, 1000u, 4882u, 4883u, 9765u, 20000u, 38000u, 333333u, 1000000u, 3000000u, 7777777u, 10000000u };
    for (u32 i = 0u; i < sizeof rates / sizeof *rates; ++i) {
        const u32 c = i % EBM_PWM_CHANNELS, real = ebm_pwm_start(c, a, rates[i]);
        assert(at_pin(a, &hz, &duty) && duty == 0.0 && fabs(hz - real) <= 0.5 && fabs(hz / rates[i] - 1.0) < 0.002);
        const double step = rates[i] <= 4882u ? 1.0 / 8192.0 : 1.0 / 2.0 / (40e6 / 2.0 / rates[i] / 2.0); /* never worse than promised */
        static const u32 duties[] = { 1u, 100u, 16384u, 32768u, 50000u, 65535u, 65536u, 0xffffffffu, 0u };
        for (u32 k = 0u; k < sizeof duties / sizeof *duties; ++k) {
            const double want = duties[k] > 65536u ? 1.0 : duties[k] / 65536.0;
            ebm_pwm_duty(c, duties[k]);
            assert(at_pin(a, &hz, &duty) && fabs(duty - want) <= step / 2.0 + 1e-9);
            assert((duties[k] || duty == 0.0) && (duties[k] < 65536u || duty == 1.0));
        }
        ebm_pwm_stop(c);
        assert(at_pin(a, &hz, &duty) && hz == 0.0 && duty == 0.0);
    }

    /* Three changes in the same period: the last one counts. */
    assert(ebm_pwm_start(3u, a, 200u));
    ebm_pwm_duty(3u, 100u);
    ebm_pwm_duty(3u, 60000u);
    ebm_pwm_duty(3u, 32768u);
    assert(at_pin(a, &hz, &duty) && duty == 0.5);
    ebm_pwm_duty(3u, 100u);
    ebm_pwm_stop(3u);
    assert(ebm_pwm_start(3u, a, 200u) && at_pin(a, &hz, &duty) && duty == 0.0);

    /* At the lowest frequency, a change takes the longest. */
    assert(ebm_pwm_start(3u, a, 10u));
    ebm_pwm_duty(3u, 60000u);
    ebm_pwm_duty(3u, 32768u);
    assert(at_pin(a, &hz, &duty) && duty == 0.5);

    /* Another channel takes the pin over. */
    assert(ebm_pwm_start(2u, a, 300u) && at_pin(a, &hz, &duty) && fabs(hz - 300.0) < 1.0);
    ebm_pwm_duty(3u, 65536u);
    ebm_pwm_stop(3u);
    assert(at_pin(a, &hz, &duty) && fabs(hz - 300.0) < 1.0 && duty == 0.0);
    ebm_pwm_stop(2u);

    /* Servo pulses, and longer ones than the period. */
    assert(ebm_pwm_start(1u, b, 50u) == 50u);
    for (u32 us = 0u; us <= 25000u; us += 125u) {
        ebm_pwm_pulse(1u, us);
        assert(at_pin(b, &hz, &duty) && fabs(duty * 1e6 / hz - (us < 20000u ? us : 20000u)) <= 1.3);
    }

    /* Four frequencies at the same time and no more, but any number of channels with one of them. */
    assert(ebm_pwm_start(0u, a, 1000u) == 1000u && ebm_pwm_start(3u, 2u, 3125u) == 3125u && ebm_pwm_start(2u, 0u, 2000u) == 2000u);
    assert(!ebm_pwm_start(4u, 18u % PINS, 4000u));
#if defined(C3)
    const u32 more = 6u;
#else
    const u32 more = 12u;
#endif
    assert(ebm_pwm_start(4u, more, 2000u));
    ebm_pwm_duty(2u, 16384u);
    ebm_pwm_duty(4u, 49152u);
    assert(at_pin(0u, &hz, &duty) && hz == 2000.0 && duty == 0.25 && at_pin(more, &hz, &duty) && hz == 2000.0 && duty == 0.75);
    ebm_pwm_stop(2u);
    assert(at_pin(more, &hz, &duty) && hz == 2000.0 && duty == 0.75); /* still has the timer */
    assert(!ebm_pwm_start(2u, 0u, 4000u));
    ebm_pwm_stop(4u);
    assert(ebm_pwm_start(2u, 0u, 5000u) == 5000u && at_pin(a, &hz, &duty) && hz == 1000.0 && at_pin(b, &hz, &duty) && hz == 50.0);
    for (u32 c = 0u; c < 40u; ++c) ebm_pwm_stop(c);
    ebm_pwm_duty(0u, 100u); /* does nothing now */
    ebm_pwm_pulse(99u, 100u);
    assert(at_pin(a, &hz, &duty) && hz == 0.0 && duty == 0.0);
}

/* ---- ADC ---- */
/* Readings and the millivolts that ESP-IDF's own code gives for them, with the eFuses of test_adc(). */
static const struct { u16 range, reading, mv; } known[] = {
#if defined(S3)
    { 0, 5, 3 }, { 0, 1025, 243 }, { 0, 2045, 482 }, { 0, 3065, 720 }, { 0, 4085, 956 },
    { 1, 5, 3 }, { 1, 1025, 319 }, { 1, 2045, 634 }, { 1, 3065, 945 }, { 1, 4085, 1256 },
    { 2, 5, 4 }, { 2, 1025, 449 }, { 2, 2045, 887 }, { 2, 3065, 1316 }, { 2, 4085, 1738 },
    { 3, 5, 4 }, { 3, 459, 399 }, { 3, 913, 775 }, { 3, 1367, 1146 }, { 3, 1821, 1519 }, { 3, 2275, 1894 }, { 3, 2729, 2261 }, { 3, 3183, 2605 }, { 3, 3637, 2904 }, { 3, 4091, 3129 },
#elif defined(C3)
    { 0, 5, 0 }, { 0, 1025, 201 }, { 0, 2045, 401 }, { 0, 3065, 600 }, { 0, 4085, 797 },
    { 1, 5, 1 }, { 1, 1025, 284 }, { 1, 2045, 565 }, { 1, 3065, 844 }, { 1, 4085, 1121 },
    { 2, 5, 2 }, { 2, 1025, 350 }, { 2, 2045, 693 }, { 2, 3065, 1034 }, { 2, 4085, 1371 },
    { 3, 5, 5 }, { 3, 459, 374 }, { 3, 913, 739 }, { 3, 1367, 1102 }, { 3, 1821, 1462 }, { 3, 2275, 1819 }, { 3, 2729, 2171 }, { 3, 3183, 2511 }, { 3, 3637, 2835 }, { 3, 4091, 3133 },
#else
    { 0, 5, 76 }, { 0, 1025, 309 }, { 0, 2045, 541 }, { 0, 3065, 773 }, { 0, 4085, 1006 },
    { 1, 5, 80 }, { 1, 1025, 388 }, { 1, 2045, 697 }, { 1, 3065, 1005 }, { 1, 4085, 1314 },
    { 2, 5, 109 }, { 2, 1025, 536 }, { 2, 2045, 963 }, { 2, 3065, 1390 }, { 2, 4085, 1817 },
    { 3, 5, 146 }, { 3, 459, 500 }, { 3, 913, 854 }, { 3, 1367, 1208 }, { 3, 1821, 1562 }, { 3, 2275, 1916 }, { 3, 2729, 2271 }, { 3, 3183, 2607 }, { 3, 3637, 2891 }, { 3, 4091, 3106 },
#endif
};

static int open_as(u32 pin, u32 range)
{
    if (pin < PINS) asked[pin] = range;
    return ebm_adc_open(pin, range);
}

static void test_adc(void)
{
#if defined(S3)
    burn(128u, 2u, 1u);
    burn(149u, 8u, 133u); burn(157u, 6u, 11u); burn(163u, 6u, 23u); burn(169u, 6u, 37u);
    burn(201u, 8u, 71u); burn(209u, 8u, 90u); burn(217u, 8u, 155u); burn(225u, 8u, 101u);
    truth[0] = 1850u + 133u; truth[1] = truth[0] + 90u + 11u; truth[2] = truth[1] + 23u; truth[3] = truth[2] + 70u + 37u;
#elif defined(C3)
    static const u32 notes[4] = { 30u, 512u + 17u, 211u, 512u + 300u };
    burn(128u, 2u, 1u);
    for (u32 r = 0u; r < 4u; ++r) burn(148u + 10u * r, 10u, 640u + 45u * r), burn(188u + 10u * r, 10u, notes[r]), truth[r] = 1640u + 45u * r;
#else
    *cell(0x3ff5a010u) = (16u | 5u) << 8; /* 1,065 mV */
    *cell(0x3ff488a0u) = 7u;
#endif
    for (u32 pin = 0u; pin < 70u; ++pin) {
        assert(ebm_adc_read(pin) == -1 && ebm_adc_read_mv(pin, 1u) == -1 && ebm_adc_to_mv(pin, 5u) == -1); /* not open */
        assert(!ebm_adc_open(pin, 4u) && open_as(pin, pin % 4u) == (memchr(pin_of, (int)pin, sizeof pin_of) != NULL));
        if (pin < PINS) code[pin] = 100u + 90u * pin;
    }
    for (u32 k = 0u; k < 2u * sizeof pin_of; ++k) { /* every pin has its own range and start value */
        const u32 pin = pin_of[k % sizeof pin_of], before = conversions;
        assert(ebm_adc_read(pin) == (i32)code[pin] && conversions == before + 2u); /* after another pin, the first one is thrown away */
        assert(ebm_adc_read(pin) == (i32)code[pin] && conversions == before + 3u);
    }

    const u32 pin = pin_of[2];
    for (u32 i = 0u; i < sizeof known / sizeof *known; ++i) {
        assert(open_as(pin, known[i].range));
        code[pin] = known[i].reading;
        const i32 mv = ebm_adc_read_mv(pin, 3u);
        if (mv - known[i].mv > 3 || known[i].mv - mv > 3) printf("range %u, reading %u: %d mV and not %u\n", known[i].range, known[i].reading, mv, known[i].mv);
        assert(mv - known[i].mv <= 3 && known[i].mv - mv <= 3 && ebm_adc_to_mv(pin, code[pin]) == mv);
    }
    for (u32 range = 0u; range < 4u; ++range) { /* never down, and never a jump */
        assert(open_as(pin, range));
        for (i32 reading = 1, mv = ebm_adc_to_mv(pin, 0u); reading < 4096; ++reading) {
            const i32 next = ebm_adc_to_mv(pin, (u32)reading);
            assert(next >= mv && next <= mv + 3);
            mv = next;
        }
    }
    code[pin] = 4095u;
    assert(ebm_adc_read_mv(pin, 65535u) == ebm_adc_to_mv(pin, 4095u));
    assert(ebm_adc_read_mv(pin, 0u) == -1 && ebm_adc_read_mv(pin, 65536u) == -1 && ebm_adc_to_mv(pin, 4096u) == -1);
    deaf = 1u;
    const u32 begin = now;
    assert(ebm_adc_read(pin) == -1 && ebm_adc_read_mv(pin, 2u) == -1 && now - begin < 10000u * CPU_MHZ); /* does not wait for ever */
    deaf = 0u;
#if defined(S3) || defined(C3)
    burn(128u, 2u, 0u); /* a chip that the factory has not measured */
    assert(open_as(pin, 3u) && ebm_adc_read(pin) >= 0 && ebm_adc_read_mv(pin, 1u) == -1);
    burn(128u, 2u, 1u);
#endif
}

#if defined(S3) || defined(C3)
/* With its pull-up, an open pin reads high, and its neighbour stays as it was. A pin that cannot do it changes nothing. */
static void test_pull_up(void)
{
    static u8 before[sizeof cells];
    for (u32 pin = 0u; pin < 70u; ++pin) {
        const u8 *const at = memchr(pin_of, (int)pin, sizeof pin_of);
        if (!at) {
            memcpy(before, cells, sizeof cells);
            assert(!ebm_adc_pull_up(pin, 1) && !ebm_adc_pull_up(pin, 0) && !memcmp(before, cells, sizeof cells));
            continue;
        }
        const u32 next = pin_of[(u32)(at - pin_of + 1) % sizeof pin_of];
        code[pin] = 3u;
        code[next] = 5u;
        assert(open_as(pin, 3u) && open_as(next, 3u) && ebm_adc_read(pin) == 3);
        assert(ebm_adc_pull_up(pin, 1) && ebm_adc_read(pin) == 4095 && ebm_adc_read(next) == 5);
        assert(ebm_adc_pull_up(pin, 1) && ebm_adc_pull_up(pin, 0) && ebm_adc_read(pin) == 3);
        assert(ebm_adc_pull_up(pin, 1) && open_as(pin, 3u) && ebm_adc_read(pin) == 3); /* opening it takes the resistor away */
    }
}

static void test_stream(void)
{
    static i16 x[EBM_ADC_BLOCK];
    assert(!ebm_adc_start(&stream, 3u, 3u, 0u, 256u) && !ebm_adc_start(&stream, 3u, 3u, 600u, 256u) && !ebm_adc_start(&stream, 3u, 3u, 90000u, 256u));
    assert(!ebm_adc_start(&stream, 3u, 3u, 50000u, 0u) && !ebm_adc_start(&stream, 3u, 3u, 50000u, 257u) && !ebm_adc_start(&stream, 30u, 3u, 50000u, 256u));
    assert(!ebm_adc_start(NULL, 3u, 3u, 50000u, 256u) && ebm_adc_next(&stream, x) == -1);
    *cell(CLOCK1_AT) = 0u;
    *cell(RESET1_AT) = EBM_BIT(6);
    static const struct { u32 hz, real, samples, late; int ends; u32 fault; } runs[] = {
        { 83333u, 83333u, 256u, 0u, 0, FINE }, { 611u, 611u, 100u, 0u, 0, FINE }, { 44100u, 43860u, 1u, 0u, 0, FINE }, { 50000u, 50000u, 255u, 2u, 0, FINE },
        { 50000u, 50000u, 256u, 6u, 1, FINE }, { 50000u, 50000u, 256u, 0u, 1, WRONG_CHANNEL }, { 50000u, 50000u, 64u, 0u, 1, SKIPPED_WORD },
        { 1000u, 1000u, 64u, 0u, 1, SHORT_BLOCK }, { 20000u, 20000u, 256u, 0u, 1, SILENT }, { 50000u, 50000u, 256u, 0u, 1, LOST_SAMPLE }
    };
    for (u32 r = 0u; r < sizeof runs / sizeof *runs; ++r) {
        u32 n = 0u, blocks = 0u;
        i32 got = 0;
        fault = runs[r].fault;
        fault_block = 9u;
        const u32 block = runs[r].samples * (CPU_MHZ * 1000000u / runs[r].real);
        asked[3] = 2u;
        assert(ebm_adc_start(&stream, 3u, 2u, runs[r].hz, runs[r].samples) == runs[r].real);
        assert(ebm_adc_read(3u) == -1 && !ebm_adc_open(2u, 3u) && !ebm_adc_start(&stream, 3u, 3u, 50000u, 256u)); /* one thing at a time */
        while (blocks < 40u && (got = ebm_adc_next(&stream, x)) >= 0) {
            if (!got) now += block / 20u;
            if (!got) continue;
            for (u32 i = 0u; i < runs[r].samples; ++i, ++n) assert(x[i] == (i16)(n & 0xfffu)); /* none missing, none twice */
            if (++blocks == 5u) now += runs[r].late * block;
        }
        assert(runs[r].ends ? got == -1 && blocks <= 9u && !armed && ebm_adc_next(&stream, x) == -1 : blocks == 40u);
        ebm_adc_stop(&stream);
        settle();
        assert(!armed && ebm_adc_next(&stream, x) == -1);
        code[3] = 1234u;
        assert(ebm_adc_read(3u) == 1234 && open_as(2u, 1u)); /* single readings work again */
    }
}
#endif

int main(void)
{
    test_pwm();
    test_adc();
#if defined(S3) || defined(C3)
    test_pull_up();
    test_stream();
#endif
    const u32 pin = pin_of[4]; /* changes sides, and back */
    double hz, duty;
    assert(open_as(pin, 3u) && ebm_pwm_start(0u, pin, 1000u) && at_pin(pin, &hz, &duty) && hz == 1000.0);
    assert(open_as(pin, 3u) && ebm_adc_read(pin) == (i32)code[pin]);
    printf("ADC_PWM_PASS\n");
    return 0;
}
