/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_pwm.h"
#include "gpio_hal.h"

/* LEDC has 4 timers that count to a power of two, and channels that compare the count with their duty. The ESP32-S3 and C3 get 40 MHz
 * from the crystal. The classic ESP32 gets 80 MHz, and its fast timers and channels are used here. */
#if defined(LX6)
#define LEDC(x)     EBM_REG(0x3ff59000u + (x))
#define TIMER(t)    LEDC(0x140u + 8u * (t))
#define CLOCK_GATE  EBM_REG(0x3ff000c0u)
#define RESET       EBM_REG(0x3ff000c4u)
#define SIGNAL      71u
#define CLOCK_MHZ   (CPU_MHZ == 40 ? 40u : 80u)
#define KEEP        EBM_BIT(31) /* in channel 0, this is the clock of all registers */
#define TAKE        0u
#else
#define LEDC(x)     EBM_REG(0x60019000u + (x))
#define TIMER(t)    LEDC(0xa0u + 8u * (t))
#define CLOCK_MHZ   40u
#define KEEP        0u
#define TAKE        EBM_BIT(4) /* these chips take new settings over only when told to */
#if defined(S3)
#define CLOCK_GATE  EBM_REG(0x600c0018u)
#define RESET       EBM_REG(0x600c0020u)
#define SIGNAL      73u
#else
#define CLOCK_GATE  EBM_REG(0x600c0010u)
#define RESET       EBM_REG(0x600c0018u)
#define SIGNAL      45u
#endif
#endif
#define CHANNEL(c, x) LEDC(20u * (c) + (x)) /* x: 0 settings, 4 start of the pulse, 8 duty, 12 change */

#define TIMERS   4u
#define MAX_BITS 13u /* with all 14 that the S3 and C3 have, "always high" would overflow */

/* The pins that can be an output, without those of the flash, USB and the serial port of the PC. */
static const u32 usable[2] = {
#if defined(S3)
    0x0027ffffu, 0x0001fffeu /* 0 to 18, 21, 33 to 48 */
#elif defined(C3)
    0x003007ffu, 0u          /* 0 to 10, 20, 21 */
#else
    0x0eeff035u, 0x00000003u /* 0, 2, 4, 5, 12 to 19, 21 to 23, 25 to 27, 32, 33 */
#endif
};

/* step: how long a timer takes to count by one, in 1/256 of the clock. users: a bit for each channel. */
static struct { u32 hz, bits, step, users; } timers[TIMERS];
static u32 pins[EBM_PWM_CHANNELS];

/* 256 * clock / 2^bits. That is 78,125 times a power of two, so it is exact and fits into 32 bits. */
static u32 clock_by(u32 bits)
{
    return 78125u << ((CLOCK_MHZ == 80u ? 18u : 17u) - bits);
}

/* The timer of a running channel, or TIMERS. */
static u32 timer_of(u32 channel)
{
    u32 t = 0u;
    while (t < TIMERS && !(channel < EBM_PWM_CHANNELS && timers[t].users >> channel & 1u)) ++t;
    return t;
}

/* An analog pin belongs to the low-power part of the chip, and on the S3 a USB reset does not change that. */
static void take_back(u32 pin)
{
#if defined(S3)
    EBM_REG(0x60008904u) |= EBM_BIT(31); /* the clock of these registers */
    if (pin <= 21u) EBM_REG(0x60008484u + 4u * pin) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28));
#elif defined(LX6)
    if (pin == 25u || pin == 26u) EBM_REG(0x3ff48484u + 4u * (pin - 25u)) &= ~(EBM_BIT(10) | EBM_BIT(17) | EBM_BIT(18)); /* from the DAC */
    if (pin == 32u) EBM_REG(0x3ff4848cu) &= ~(EBM_BIT(17) | EBM_BIT(22) | EBM_BIT(23));
    if (pin == 33u) EBM_REG(0x3ff4848cu) &= ~(EBM_BIT(18) | EBM_BIT(27) | EBM_BIT(28));
#else
    (void)pin;
#endif
}

static void set_steps(u32 channel, u32 steps)
{
#if defined(LX6)
    /* A change comes with the next period, and then keeps the channel busy for one more. ESP-IDF never writes to this chip's registers before
     * that is over, because it confuses the chip. The longest is 200 ms, at 10 Hz. */
    for (const u32 begin = cycles(); CHANNEL(channel, 12u) >> 31 && cycles() - begin < CPU_MHZ * 250000u;) {}
#endif
    CHANNEL(channel, 8u) = steps << 4;
    CHANNEL(channel, 12u) = EBM_BIT(31) | EBM_BIT(30) | 1u << 20 | 1u << 10;
    CHANNEL(channel, 0u) |= TAKE;
    ebm_memw();
}

u32 ebm_pwm_start(u32 channel, u32 pin, u32 hz)
{
    if (channel >= EBM_PWM_CHANNELS || pin > EBM_GPIO_MAX || !(usable[pin / 32u] >> pin % 32u & 1u) || hz < 10u || hz > 10000000u) return 0u;
    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) if (c == channel || pins[c] == pin) ebm_pwm_stop(c);

    u32 t = 0u;
    while (t < TIMERS && !(timers[t].users && timers[t].hz == hz)) ++t; /* one that already has this frequency */
    if (t == TIMERS) for (t = 0u; t < TIMERS && timers[t].users; ++t) {} /* or a free one */
    if (t == TIMERS) return 0u;
    if (!(timers[0].users | timers[1].users | timers[2].users | timers[3].users)) { /* begin with clean registers */
        CLOCK_GATE |= EBM_BIT(11);
        RESET |= EBM_BIT(11);
        RESET &= ~EBM_BIT(11);
#if defined(LX6)
        CHANNEL(0u, 0u) = EBM_BIT(31);
        LEDC(0x190u) = 1u;
#else
        LEDC(0xd0u) = EBM_BIT(31) | 3u; /* the crystal */
#endif
    }
    if (!timers[t].users) {
        u32 bits = MAX_BITS;
        while (clock_by(bits) / hz < 256u) --bits; /* a step cannot be shorter than the clock */
        timers[t].hz = hz;
        timers[t].bits = bits;
        timers[t].step = (clock_by(bits) + hz / 2u) / hz;
#if defined(LX6)
        const u32 settings = EBM_BIT(25) | timers[t].step << 5 | bits;
        TIMER(t) = settings | EBM_BIT(24); /* start from 0 */
        ebm_memw();
        delay_us(2u);
        TIMER(t) = settings;
#else
        const u32 settings = EBM_BIT(25) | timers[t].step << 4 | bits;
        TIMER(t) = settings | EBM_BIT(23);
        ebm_memw();
        delay_us(2u);
        TIMER(t) = settings;
#endif
    }
    timers[t].users |= EBM_BIT(channel);
    pins[channel] = pin;
    CHANNEL(channel, 4u) = 0u;
    CHANNEL(channel, 0u) = (CHANNEL(channel, 0u) & KEEP) | EBM_BIT(2) | t;
    set_steps(channel, 0u);

    take_back(pin);
    ebm_gpio_pad_cfg(pin, 1, 0, 2u); /* with its input on, so that ebm_gpio_read() shows what the pin does */
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_route_out(pin, SIGNAL + channel, 1);
    ebm_gpio_out_enable(pin, 1);
    return (clock_by(timers[t].bits) + timers[t].step / 2u) / timers[t].step;
}

void ebm_pwm_duty(u32 channel, u32 duty)
{
    const u32 t = timer_of(channel);
    if (t == TIMERS) return;
    if (duty > 65536u) duty = 65536u;
    set_steps(channel, ((duty << timers[t].bits) + 32768u) >> 16);
}

void ebm_pwm_pulse(u32 channel, u32 us)
{
    const u32 t = timer_of(channel);
    if (t == TIMERS) return;
    if (us > 100000u) us = 100000u; /* a period of 10 Hz */
    const u32 steps = (us * 256u * CLOCK_MHZ + timers[t].step / 2u) / timers[t].step, all = 1u << timers[t].bits;
    set_steps(channel, steps < all ? steps : all);
}

void ebm_pwm_stop(u32 channel)
{
    const u32 t = timer_of(channel);
    if (t == TIMERS) return;
    ebm_gpio_write(pins[channel], 0);
    ebm_gpio_route_out(pins[channel], EBM_GPIO_SIMPLE, 1);
    CHANNEL(channel, 0u) = (CHANNEL(channel, 0u) & KEEP) | TAKE;
    ebm_memw();
    timers[t].users &= ~EBM_BIT(channel);
}
