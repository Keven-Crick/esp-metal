/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Do drivers/ebm_pwm.c and drivers/ebm_adc.c do on a real board what their headers say? For the ESP32-S3, C3 and classic ESP32. Nothing may be
 * connected to the pins: this drives those in out[] and listens to those in in[]. If one in out[] does not follow the chip's weak resistors, it
 * is connected to something, and the program stops before it drives any.
 *
 * PWM: the program looks at the pins itself and measures with the CPU clock. Both come from the same crystal, so this does not show how exact
 * the crystal is.
 * ADC: the chip's own weak resistors pull a pin to 0 V, to 3.3 V or halfway. So this shows that the right pin is read and that the ranges agree
 * as far as they reach, but not how exact the millivolts are.
 * Samples without a gap: the resistors move the pin at times that only the CPU clock decides, and each step has to show at the sample that
 * belongs to its time. At the end that runs together with sound and with pictures for a display, which use the same DMA.
 *
 * It starts by itself and takes about 25 seconds. Lines with a result end with ok or WRONG.
 *
 * Build: make -C baremetal CHIP=esp32 TARGET=ram APP=starter MAIN=../bench/firmware/adc_pwm_main.c OUT=/tmp/adc_pwm \
 *          EXTRA_SRC="drivers/ebm_adc.c drivers/ebm_pwm.c" EXTRA_INC=-Idrivers
 * For CHIP=s3 and c3, add audio/audio_hw.c drivers/spi_display.c to EXTRA_SRC, and make it EXTRA_INC="-Idrivers -Iaudio". */
#include "ebm_adc.h"
#include "ebm_pwm.h"
#include "gpio_hal.h"
#if !defined(LX6)
#include "ebm_audio.h"
#endif

#define SECOND (CPU_MHZ * 1000000u) /* in CPU cycles */

#if defined(S3)
static const u8 out[] = { 11u, 12u, 13u, 14u, 15u, 16u, 17u, 18u, 1u }, in[] = { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u };
enum { PULLED = 10, BCK = 11, WS = 12, DOUT = 13, SCK = 14, CS = 15, MOSI = 16, DC = 17 };
#elif defined(C3)
static const u8 out[] = { 3u, 4u, 5u, 6u, 7u, 10u, 0u, 1u }, in[] = { 4u, 0u, 1u, 2u, 3u };
enum { PULLED = 5, BCK = 5, WS = 6, DOUT = 7, SCK = 10, CS = 3, MOSI = 1, DC = 0 };
#else
static const u8 out[] = { 16u, 17u, 18u, 19u, 21u, 22u, 23u, 32u }, in[] = { 32u, 33u, 34u, 35u, 36u, 37u, 38u, 39u };
enum { PULLED = 2 }; /* the other pins have no resistors */
#endif

static u32 wrong;

static void say(const char *name, u32 value)
{
    put(' ');
    text(name);
    put('=');
    number(value);
}

static void judge(int right)
{
    text(right ? " ok" : " WRONG");
    newline();
    wrong += !right;
}

static u32 noise(void)
{
    static u32 r = 2463534242u;
    r ^= r << 13;
    r ^= r >> 17;
    return r ^= r << 5;
}

static u32 distance(u32 a, u32 b)
{
    return a > b ? a - b : b - a;
}

enum { FREE, DOWN, UP, HALF };

/* The weak resistors of an analog pin, about 45 kOhm each. */
static void pull(u32 pin, u32 how)
{
#if defined(S3)
    EBM_REG(0x60008484u + 4u * pin) = EBM_BIT(19) | (how & DOWN ? EBM_BIT(28) : 0u) | (how & UP ? EBM_BIT(27) : 0u);
#elif defined(C3)
    EBM_REG(0x60009004u + 4u * pin) = EBM_IOMUX_GPIO_FN | (how & DOWN ? EBM_BIT(7) : 0u) | (how & UP ? EBM_BIT(8) : 0u);
#else
    const u32 up = pin == 32u ? 22u : 27u; /* down is the next bit */
    EBM_REG(0x3ff4848cu) = (EBM_REG(0x3ff4848cu) & ~(3u << up)) | (how & UP ? 1u << up : 0u) | (how & DOWN ? 2u << up : 0u);
#endif
    ebm_memw();
}

/* Nothing is connected to a pin that follows the chip's weak resistors. */
static int all_free(void)
{
    u32 held = 0u;
    for (u32 i = 0u; i < sizeof out; ++i) {
        const u32 pad = ebm_iomux_reg_addr(out[i]);
        ebm_gpio_out_enable(out[i], 0);
#if defined(S3)
        EBM_REG(0x60008904u) |= EBM_BIT(31);
        EBM_REG(0x60008484u + 4u * out[i]) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28)); /* other firmware may have made it analog */
#elif defined(LX6)
        if (out[i] == 32u) EBM_REG(0x3ff4848cu) &= ~EBM_BIT(17);
#endif
        for (u32 up = 0u; up < 2u; ++up) {
            EBM_REG(pad) = EBM_IOMUX_GPIO_FN | EBM_BIT(9) | EBM_BIT(7u + up);
#if defined(LX6)
            if (out[i] == 32u) pull(32u, up ? UP : DOWN); /* its resistors are not in the IO_MUX */
#endif
            delay_us(500u);
            if (ebm_gpio_read(out[i]) == (int)up) continue;
            text("held");
            say("pin", out[i]);
            say("at", !up);
            newline();
            ++held;
        }
        EBM_REG(pad) = EBM_IOMUX_GPIO_FN | EBM_BIT(9);
    }
    return !held;
}

/* ---- PWM ---- */

/* Waits until the pin has this level, and returns when that was. Gives up after about half a second. */
static u32 when(u32 pin, int level)
{
    for (u32 n = noise() % 16u; n > 0u; --n) ebm_compiler_barrier(); /* or the loop could fall into step with the pin, and always be late */
    for (u32 n = 0u; ebm_gpio_read(pin) != level && n < SECOND / 32u; ++n) {}
    return cycles();
}

/* Follows the pin for some periods. */
static void look(u32 channel, u32 pin, u32 hz, u32 duty)
{
    const u32 periods = hz < 80u ? 4u : hz > 40000u ? 2000u : hz / 20u;
    u32 whole = 0u, high = 0u;
    (void)when(pin, 0);
    u32 rise = when(pin, 1);
    for (u32 n = 0u; n < periods; ++n) {
        const u32 fall = when(pin, 0), next = when(pin, 1);
        high += fall - rise;
        whole += next - rise;
        rise = next;
    }
    const u32 got = whole / periods * 16u + whole % periods * 16u / periods, want = SECOND / hz * 16u + SECOND % hz * 16u / hz; /* 1/16 cycles */
    u32 a = high, b = whole;
    for (; b > 65535u; b >>= 1) a >>= 1;
    const u32 share = b ? a * 65536u / b : 0u;
    text("pwm");
    say("channel", channel);
    say("pin", pin);
    say("hz", hz);
    say("duty", duty);
    say("periods", periods);
    say("cycles", whole);
    say("high", high);
    judge(distance(got, want) <= want / 450u + 16u && distance(share, duty) <= 64u + 65536u * 24u / (got / 16u + 1u));
}

/* Too fast to follow. So this looks at random moments and sorts what it sees by the place in the period, which has to be a whole number of CPU
 * cycles. Only if the frequency is right, high and low stay apart. Otherwise nearly half of the looks are mixed. Near an edge some are in any
 * case, because a look takes a few cycles: on the classic ESP32, a period of 10 MHz has only 16. */
static void sort(u32 channel, u32 pin, u32 hz, u32 duty)
{
    static u16 seen[256], high[256];
    const u32 period = SECOND / hz, looks = 20000u;
    const u32 begin = cycles();
    u32 mixed = 0u, all = 0u;
    for (u32 i = 0u; i < period; ++i) seen[i] = high[i] = 0u;
    for (u32 i = 0u; i < looks; ++i) {
        for (u32 n = noise() % 64u; n > 0u; --n) ebm_compiler_barrier();
        const u32 place = (cycles() - begin) % period;
        const int level = ebm_gpio_read(pin);
        ++seen[place];
        high[place] = (u16)(high[place] + level);
    }
    for (u32 i = 0u; i < period; ++i) {
        all += high[i];
        mixed += 2u * high[i] < seen[i] ? high[i] : seen[i] - high[i];
    }
    text("pwm fast");
    say("channel", channel);
    say("pin", pin);
    say("hz", hz);
    say("duty", duty);
    say("looks", looks);
    say("high", all);
    say("mixed", mixed);
    judge(mixed < looks * 3u / 8u && distance(all, duty / 16u * looks / 4096u) < looks / 20u);
}

static void still(const char *name, u32 pin, int level)
{
    u32 other = 0u;
    for (const u32 begin = cycles(); cycles() - begin < SECOND / 50u;) other += ebm_gpio_read(pin) != level;
    text("pwm ");
    text(name);
    say("pin", pin);
    say("wrong_looks", other);
    judge(!other);
}

/* The duty jumps between a quarter and three quarters at random moments. Every pulse has to be one of the two, the one that was set last before
 * it began, and every period complete. */
static void jump(void)
{
    const u32 pin = out[0], quarter = SECOND / 4000u;
    u32 duty = 16384u, changes = 0u, longer = 0u, old = 0u, most = 0u, pause = quarter, changed = cycles();
    ebm_pwm_duty(0u, duty);
    delay_us(3000u);
    (void)when(pin, 0);
    u32 rise = when(pin, 1);
    for (u32 n = 0u; n < 2000u; ++n) {
        u32 edge[2] = { rise, rise };
        const int sure = rise - changed > 2u * CPU_MHZ, want = duty > 32768u; /* a change right before the edge may come later */
        for (int level = 0; level < 2; ++level) {
            while (ebm_gpio_read(pin) != level && cycles() - rise < SECOND / 10u) {
                if (cycles() - changed < pause) continue;
                ebm_pwm_duty(0u, duty ^= 49152u ^ 16384u);
                changed = cycles();
                pause = noise() % (8u * quarter);
#if defined(LX6)
                pause += 8u * quarter; /* before that, the next change would wait for this one, and the program miss an edge */
#endif
                ++changes;
            }
            edge[level] = cycles();
        }
        const u32 pulse = edge[0] - rise, a = distance(pulse, quarter), b = distance(pulse, 3u * quarter), c = distance(edge[1] - rise, 4u * quarter);
        const u32 off = (a < b ? a : b) > c ? (a < b ? a : b) : c;
        longer += b < a;
        old += sure && (b < a) != want;
        if (off > most) most = off;
        rise = edge[1];
    }
    text("pwm jumps");
    say("periods", 2000u);
    say("changes", changes);
    say("long_pulses", longer);
    say("old_ones", old);
    say("off_by_at_most_ns", most * 1000u / CPU_MHZ);
    judge(most < 5u * CPU_MHZ && longer > 500u && longer < 1500u && !old);
}

static void test_pwm(void)
{
    static const u32 slow[] = { 10u, 1000u, 4882u, 20000u, 38000u, 100000u, 200000u }, four[] = { 1000u, 2000u, 5000u, 20000u };
    for (u32 i = 0u; i < sizeof slow / sizeof *slow; ++i) {
        const u32 c = i % EBM_PWM_CHANNELS;
        const u32 real = ebm_pwm_start(c, out[c], slow[i]);
        ebm_pwm_duty(c, 16384u);
        delay_us(2u * 1000000u / slow[i] + 100u);
        text("pwm");
        say("wanted", slow[i]);
        say("real", real);
        newline();
        look(c, out[c], slow[i], 16384u);
        ebm_pwm_stop(c);
    }
    for (u32 hz = 1000000u; hz <= 10000000u; hz *= 10u) {
        (void)ebm_pwm_start(1u, out[1], hz);
        ebm_pwm_duty(1u, 32768u);
        delay_us(100u);
        sort(1u, out[1], hz, 32768u);
    }
    ebm_pwm_stop(1u);

    (void)ebm_pwm_start(0u, out[0], 50u); /* a servo: pulses of 1, 1.5 and 2 ms in 20 */
    for (u32 us = 1000u; us <= 2000u; us += 500u) {
        ebm_pwm_pulse(0u, us);
        delay_us(40000u);
        look(0u, out[0], 50u, us * 4096u / 1250u);
    }

    (void)ebm_pwm_start(0u, out[0], 1000u);
    jump();
    u32 took[3];
    for (u32 i = 0u; i < 3u; ++i) { /* the last of three quick changes counts */
        took[i] = cycles();
        ebm_pwm_duty(0u, i == 2u ? 19661u : i ? 58982u : 6554u);
        took[i] = cycles() - took[i];
    }
    text("pwm three_changes");
    for (u32 i = 0u; i < 3u; ++i) say("ns", took[i] * 1000u / CPU_MHZ);
    judge(took[0] < SECOND / 450u && took[1] < SECOND / 450u && took[2] < SECOND / 450u); /* two periods on the classic ESP32, as ebm_pwm.h says */
    delay_us(2500u);
    look(0u, out[0], 1000u, 19661u);
    ebm_pwm_duty(0u, 65536u);
    delay_us(2500u);
    still("always_high", out[0], 1);
    ebm_pwm_duty(0u, 0u);
    delay_us(2500u);
    still("always_low", out[0], 0);

    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) { /* all at the same time, with four frequencies */
        (void)ebm_pwm_start(c, out[c], four[c % 4u]);
        ebm_pwm_duty(c, 6000u * (c + 1u));
    }
    delay_us(5000u);
    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) look(c, out[c], four[c % 4u], 6000u * (c + 1u));
    ebm_pwm_stop(1u);
    still("stopped", out[1], 0);
    look(5u, out[5], 2000u, 36000u); /* has the same timer, and goes on */
    for (u32 c = 0u; c < EBM_PWM_CHANNELS; ++c) ebm_pwm_stop(c);
}

/* ---- ADC ---- */

/* One pin is pulled up and all others down. Only this one may read high. */
static void test_pins(void)
{
    u32 held = 0u; /* a bit for each pin that the board holds high */
    for (u32 i = 0u; i < sizeof in; ++i) wrong += !ebm_adc_open(in[i], 3u);
    for (u32 i = 0u; i < PULLED; ++i) pull(in[i], DOWN);
    delay_us(2000u);
    for (u32 i = 0u; i < PULLED; ++i) if (ebm_adc_read(in[i]) > 400) held |= EBM_BIT(i);
    for (u32 i = 0u; i < sizeof in; ++i) {
        text("adc");
        say("pin", in[i]);
        if (i >= PULLED || held >> i & 1u) {
            say(i >= PULLED ? "no_resistors_here_it_reads" : "held_by_the_board_it_reads", (u32)ebm_adc_read(in[i]));
            newline();
            continue;
        }
        const i32 down = ebm_adc_read(in[i]);
        pull(in[i], UP);
        delay_us(2000u);
        const i32 up = ebm_adc_read(in[i]), mv = ebm_adc_read_mv(in[i], 16u);
        i32 others = 0;
        for (u32 k = 0u; k < PULLED; ++k) {
            const i32 r = k == i || held >> k & 1u ? 0 : ebm_adc_read(in[k]);
            if (r > others) others = r;
        }
        pull(in[i], DOWN);
        delay_us(2000u);
        say("down", (u32)down);
        say("up", (u32)up);
        say("up_mv", (u32)mv);
        say("others_at_most", (u32)others);
        judge(down >= 0 && down <= 400 && up >= 3500 && others <= 400);
    }
    text("adc pins");
    say("held", held);
    judge(!(held & (held - 1u)));
}

#if !defined(LX6)
/* How many microseconds it takes until a pin reads high, or low. At most 100 ms. */
static u32 until(u32 pin, int high)
{
    const u32 begin = cycles();
    u32 us = 0u;
    while (us < 100000u) {
        const i32 reading = ebm_adc_read(pin);
        us = (cycles() - begin) / CPU_MHZ;
        if (high ? reading >= 3500 : reading >= 0 && reading <= 1000) break;
    }
    return us;
}

/* ebm_adc_pull_up() lifts an open pin to the top of the range and lets it fall again. So does opening it once more. An open pin has no voltage of its
 * own: it rises a little by itself, and each reading takes some of that away. So this also shows it after a pause and after many readings. */
static void test_pull_up(void)
{
    u32 tried = 0u;
    for (u32 i = 0u; i < sizeof in; ++i) {
        const u32 pin = in[i];
        int right = ebm_adc_open(pin, 3u);
        const i32 top = ebm_adc_to_mv(pin, 4095u);
        delay_us(20000u);
        const i32 paused = ebm_adc_read_mv(pin, 16u);
        for (u32 k = 0u; k < 1000u; ++k) (void)ebm_adc_read(pin);
        const i32 sampled = ebm_adc_read_mv(pin, 16u);
        text("adc pull_up");
        say("pin", pin);
        say("open_after_20_ms_mv", (u32)paused);
        say("open_after_1000_readings_mv", (u32)sampled);
        if (sampled > 1000) {
            text(" held_by_the_board");
            newline();
            continue;
        }
        ++tried;
        right &= ebm_adc_pull_up(pin, 1);
        const u32 rise = until(pin, 1);
        delay_us(1000u);
        const i32 up = ebm_adc_read_mv(pin, 16u);
        right &= ebm_adc_pull_up(pin, 0);
        const u32 fall = until(pin, 0);
        delay_us(1000u);
        const i32 off = ebm_adc_read_mv(pin, 16u);
        right &= ebm_adc_pull_up(pin, 1) && ebm_adc_open(pin, 3u) && until(pin, 0) < 100000u;
        say("up_mv", (u32)up);
        say("after_us", rise);
        say("off_mv", (u32)off);
        say("after_us", fall);
        judge(right && up >= top - 50 && paused < 1000 && off >= 0 && off < 1000 && rise < 100000u && fall < 100000u);
    }
    text("adc pull_up");
    say("pins", tried);
    judge(tried + 1u >= sizeof in && !ebm_adc_pull_up(SCK, 1)); /* this one is not an analog pin */
}
#endif

/* Each range has to show the same voltage, or its end if that is lower. */
static void test_ranges(void)
{
    const u32 pin = in[0];
    u32 volts = 0u; /* in mV, by the widest range */
    for (u32 range = 4u; range-- > 0u;) {
        (void)ebm_adc_open(pin, range);
        pull(pin, HALF);
        delay_us(2000u);
        const u32 end = (u32)ebm_adc_to_mv(pin, 4095u), reading = (u32)ebm_adc_read(pin), mv = (u32)ebm_adc_read_mv(pin, 1000u);
        if (range == 3u) volts = mv;
        text("adc");
        say("range", range);
        say("ends_at_mv", end);
        say("half_reads", reading);
        say("half_mv", mv);
        judge(volts > 1000u && volts < 2300u && distance(mv, volts < end ? volts : end) <= 100u);
    }

    (void)ebm_adc_open(pin, 3u);
    pull(pin, HALF);
    delay_us(2000u);
    i32 low = 4095, high = 0;
    const u32 begin = cycles();
    for (u32 i = 0u; i < 1000u; ++i) {
        const i32 r = ebm_adc_read(pin);
        if (r < low) low = r;
        if (r > high) high = r;
    }
    const u32 took = cycles() - begin;
    const u32 raw = temperature(); /* uses parts of the same converter */
    const i32 after = ebm_adc_read(pin);
    text("adc 1000_readings");
    say("ns_each", took / CPU_MHZ);
    say("lowest", (u32)low);
    say("highest", (u32)high);
    say("temperature_raw", raw);
    say("then", (u32)after);
    judge(low >= 1000 && high - low < 400 && after > low - 100 && after < high + 100);

    /* The pin changes sides: PWM, and ADC again. */
    wrong += !ebm_pwm_start(0u, pin, 1000u);
    ebm_pwm_duty(0u, 32768u);
    delay_us(2500u);
    look(0u, pin, 1000u, 32768u);
    ebm_pwm_stop(0u);
    (void)ebm_adc_open(pin, 3u);
    pull(pin, UP);
    delay_us(2000u);
    text("adc after_pwm");
    const i32 up = ebm_adc_read(pin);
    say("up", (u32)up);
    judge(up >= 3500);
}

/* ---- Samples without a gap ---- */

#if !defined(LX6)
static ebm_adc_stream_t adc;
static i16 x[EBM_ADC_BLOCK];

/* Sound and pictures, with nobody there to hear or see them. */
static i16 sound[EBM_I2S_BLOCKS][2u * 256u];
static ebm_i2s_ring_t ring;
static const ebm_i2s_cfg_t amplifier = { .sample_rate_hz = 16000u, .pin_bck = BCK, .pin_ws = WS, .pin_dout = DOUT, .pin_mclk = -1 };
static const ebm_spi_disp_cfg_t display = { .bus = EBM_DISP_BUS_SPI1, .pin_cs = CS, .pin_sck = SCK, .pin_d0 = MOSI, .pin_dc = DC, .pin_rst = -1,
                                            .clock_hz = 20000000u };
static u8 picture[4092];
static ebm_gdma_tx_desc_t list[2];
static u32 blocks_played, pictures, picture_errors;

static void play(void)
{
    while (ebm_i2s_ring_next(&ring)) ++blocks_played;
    if (pictures && !ebm_spi_disp_wait_dma()) ++picture_errors;
    if (!ebm_spi_disp_start_dma(&display, picture, sizeof picture, 0u, list, 2u)) ++picture_errors;
    ++pictures;
}

/* The pin goes up and down at random moments. */
static void steps(u32 hz, u32 samples, u32 ms, int busy)
{
    static u32 at[128]; /* when the steps were that have not shown up yet, in CPU cycles since the start */
    const u32 pin = in[0], real = ebm_adc_start(&adc, pin, 3u, hz, samples), begin = adc.since;
    const u32 each = adc.ticks * (SECOND / EBM_ADC_TIMER_HZ), want = ms * (SECOND / 1000u) / (each * samples);
    u32 n = 0u, blocks = 0u, made = 0u, found = 0u, direction = DOWN, pause = 50u * each, last = 0u;
    i32 level = 0, first = 0x7fffffff, latest = -0x7fffffff, got = 0;
    pull(pin, direction);
    while (real && blocks < want && (got = ebm_adc_next(&adc, x)) >= 0) {
        for (u32 i = 0u; got && i < samples; ++i, ++n) {
            if ((x[i] > 2048) == level) continue;
            level ^= 1;
            if (n < 20u) continue; /* how the pin was before */
            const i32 late = (i32)(n * each - at[found++ % 128u]);
            if (late < first) first = late;
            if (late > latest) latest = late;
        }
        blocks += (u32)got;
        if (busy) play();
        const u32 now = cycles() - begin;
        if (now - last > pause && made - found < 127u) {
            at[made++ % 128u] = now;
            pull(pin, direction ^= DOWN | UP);
            last = now;
            pause = (30u + noise() % 200u) * each;
        }
    }
    ebm_adc_stop(&adc);
    text(busy ? "stream with_sound_and_pictures" : "stream");
    say("hz", hz);
    say("real", real);
    say("samples", n);
    say("in_blocks_of", samples);
    say("steps", found);
    say("not_seen", made - found);
    say("cycles_per_sample", each);
    say("spread", found ? (u32)(latest - first) : 0u);
    judge(got >= 0 && blocks == want && found >= 5u && made - found < 20u && (u32)(latest - first) < each + each / 3u);
}

/* ebm_adc_pull_up() works here as well, but only after ebm_adc_start(). That opens the pin, so a resistor from before is gone. */
static void pull_up_in_a_stream(void)
{
    const u32 pin = in[0];
    i32 seen[3] = { 0, 4095, 0 }; /* the highest sample before, the lowest one with the resistor, and the highest one after that */
    int right = ebm_adc_open(pin, 3u) && ebm_adc_pull_up(pin, 1) && ebm_adc_start(&adc, pin, 3u, 50000u, 250u);
    for (u32 block = 0u; right && block < 30u;) {
        const i32 got = ebm_adc_next(&adc, x);
        right = got >= 0;
        if (got <= 0) continue;
        const u32 part = block / 10u;
        for (u32 i = 0u; block % 10u >= 5u && i < 250u; ++i) /* a block takes 5 ms. The first five are for the voltage to settle */
            if (part == 1u ? x[i] < seen[part] : x[i] > seen[part]) seen[part] = x[i];
        if (++block % 10u == 0u) right = ebm_adc_pull_up(pin, block == 10u);
    }
    ebm_adc_stop(&adc);
    text("stream pull_up");
    say("before_at_most_mv", (u32)ebm_adc_to_mv(pin, (u32)seen[0]));
    say("on_at_least_mv", (u32)ebm_adc_to_mv(pin, (u32)seen[1]));
    say("off_at_most_mv", (u32)ebm_adc_to_mv(pin, (u32)seen[2]));
    judge(right && seen[0] < 1000 && seen[1] >= 3500 && seen[2] < 1000);
}

static void test_stream(void)
{
    const u32 pin = in[0];
    pull_up_in_a_stream();
    steps(83333u, 256u, 10000u, 0);
    steps(50000u, 64u, 2000u, 0);
    steps(1000u, 16u, 2000u, 0);
    steps(611u, 1u, 1500u, 0);

    /* A program that comes much too late has to hear about it, and can start again. */
    u32 blocks = 0u;
    i32 got = 0;
    (void)ebm_adc_start(&adc, pin, 3u, 50000u, 256u);
    while (blocks < 3u && (got = ebm_adc_next(&adc, x)) >= 0) blocks += (u32)got;
    const i32 before = got, single = ebm_adc_read(pin);
    delay_us(6u * 5120u);
    while ((got = ebm_adc_next(&adc, x)) >= 0 && blocks < 20u) blocks += (u32)got;
    (void)ebm_adc_open(pin, 3u);
    pull(pin, UP);
    delay_us(2000u);
    const i32 up = ebm_adc_read(pin);
    text("stream too_late");
    say("blocks", blocks);
    say("ended", got < 0);
    say("single_reading_after", (u32)up);
    judge(before == 1 && single == -1 && got == -1 && blocks < 8u && up >= 3500);

    /* The DMA has other users. */
    ebm_i2s_clk_plan_t plan;
    wrong += !ebm_i2s_calc_clkm(160000000u, amplifier.sample_rate_hz, &plan);
    wrong += !ebm_i2s_tx_init(&amplifier) || !ebm_i2s_ring_start(&ring, sound[0], sizeof sound[0]) || !ebm_spi_disp_init(&display);
    const u32 begin = cycles(), block = plan.clkm_div_num * plan.bck_div_num * 32u * 256u / 160u * CPU_MHZ; /* CPU cycles for one of sound */
    steps(83333u, 256u, 3000u, 1);
    steps(20000u, 128u, 1000u, 1);
    const u32 until = blocks_played;
    for (const u32 t = cycles(); cycles() - t < SECOND;) play();
    const u32 expected = (cycles() - begin) / block;
    text("dma");
    say("sound_blocks", blocks_played);
    say("expected", expected);
    say("after_the_adc", blocks_played - until);
    say("pictures", pictures);
    say("errors", picture_errors + ebm_spi_disp_dma_errors());
    judge(distance(blocks_played, expected) <= 5u && blocks_played - until > 50u && pictures > 1000u && !picture_errors);
    ebm_i2s_tx_stop();
}
#endif

int main(void)
{
    send_log();
    line("cpu_mhz", CPU_MHZ);
    if (!all_free()) {
        text("Something is connected, so no pin was driven");
        newline();
        line("ok", 0u);
        line("DONE", 0u);
        return 0;
    }
    test_pwm();
    test_pins();
#if !defined(LX6)
    test_pull_up();
#endif
    test_ranges();
#if !defined(LX6)
    test_stream();
#endif
    text("wrong");
    say("lines", wrong);
    newline();
    line("ok", !wrong);
    line("DONE", 0u);
    return 0;
}
