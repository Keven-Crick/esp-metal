/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Do drivers/ebm_irq.c, ebm_uart.c, ebm_spi.c and ebm_probe.h do on a real board what their headers say? For the ESP32-S3, C3 and classic ESP32.
 * The last one has no ebm_spi.h. Nothing may be connected to the pins in out[], because this drives them. If one does not follow the chip's weak
 * resistors, it is connected to something, and the program stops before it drives any.
 *
 * It needs no wires. SPI and the serial port hear themselves on one pin. But that would also work if both directions had the same mistake. So the CPU
 * plays the other side as well, with plain pins: a chip that follows the SPI clock, and another serial port.
 * Times are measured with the CPU clock. It comes from the same crystal as the rest, so this does not show how exact the crystal is.
 *
 * For the first 5 seconds only ebm_probe.h prints. Run this once with the port open, and once with the port closed for at least 8 seconds: then
 * the S3 and C3 have to drop every line. After that, the program waits until somebody reads.
 * It starts by itself and takes about 10 seconds. Lines with a result end with ok or WRONG.
 *
 * Build: make -C baremetal CHIP=esp32 TARGET=ram APP=starter MAIN=../bench/firmware/spi_uart_irq_main.c OUT=/tmp/spi_uart_irq \
 *          EXTRA_SRC="drivers/ebm_irq.c drivers/ebm_uart.c" EXTRA_INC="-Idrivers -DEBM_PROBE"
 * For CHIP=s3 and c3, add drivers/ebm_spi.c to EXTRA_SRC. */
#include "ebm_irq.h"
#include "ebm_probe.h"
#include "ebm_uart.h"
#include "gpio_hal.h"
#if !defined(LX6)
#include "ebm_spi.h"
#endif

#define SECOND (CPU_MHZ * 1000000u) /* in CPU cycles */

/* HIGH is one of the pins from 32 on, where the chip has them: their interrupts have registers of their own. */
#if defined(S3)
static const u8 out[] = { 11u, 47u, 13u, 14u, 15u, 16u };
enum { LOW = 11, HIGH = 47, OTHER = 13, SCK = 14, CS = 15, DATA = 16 };
#elif defined(C3)
static const u8 out[] = { 3u, 4u, 5u, 6u, 7u, 10u };
enum { LOW = 3, HIGH = 4, OTHER = 5, SCK = 6, CS = 7, DATA = 10 };
#else
static const u8 out[] = { 18u, 32u, 17u, 16u };
enum { LOW = 18, HIGH = 32, OTHER = 17, DATA = 16 };
#endif

/* Slots and numbers of ebm_probe.h */
enum { EMPTY, PAUSE, TICK, TRANSFER };
enum { ROUNDS, COUNTDOWN };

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

static void wait_ns(u32 ns)
{
    for (const u32 begin = cycles(); cycles() - begin < ns / 10u * CPU_MHZ / 100u;) {}
}

/* Does it follow the chip's weak resistors? Then nobody drives it, and nothing is connected. */
static int follows(u32 pin)
{
    const u32 pad = ebm_iomux_reg_addr(pin);
    u32 right = 0u;
    for (u32 up = 0u; up < 2u; ++up) {
        EBM_REG(pad) = EBM_IOMUX_GPIO_FN | EBM_BIT(9) | EBM_BIT(7u + up);
#if defined(LX6) /* the resistors of this pin are not in the IO_MUX */
        if (pin == 32u) EBM_REG(0x3ff4848cu) = (EBM_REG(0x3ff4848cu) & ~(3u << 22)) | (up ? 1u : 2u) << 22;
#endif
        delay_us(500u);
        right += ebm_gpio_read(pin) == (int)up;
    }
    EBM_REG(pad) = EBM_IOMUX_GPIO_FN | EBM_BIT(9);
    return right == 2u;
}

static int all_free(void)
{
    u32 held = 0u;
    for (u32 i = 0u; i < sizeof out; ++i) {
        ebm_gpio_out_enable(out[i], 0);
        ebm_gpio_route_out(out[i], EBM_GPIO_SIMPLE, 1);
#if defined(S3)
        EBM_REG(0x60008904u) |= EBM_BIT(31); /* other firmware may have made it analog */
        if (out[i] <= 21u) EBM_REG(0x60008484u + 4u * out[i]) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28));
#elif defined(LX6)
        if (out[i] == 32u) EBM_REG(0x3ff4848cu) &= ~EBM_BIT(17);
#endif
        if (follows(out[i])) continue;
        text("held");
        say("pin", out[i]);
        say("at", (u32)ebm_gpio_read(out[i]));
        newline();
        ++held;
    }
    return !held;
}

/* ---- ebm_probe.h ---- */

/* What something costs in CPU cycles, without interrupts. 1,000 times each. */
#define COST(name, what)                                  \
    static void name(u32 *all, u32 *most)                 \
    {                                                     \
        *all = *most = 0u;                                \
        for (u32 i = 0u; i < 1000u; ++i) {                \
            const u32 begin = cycles();                   \
            what;                                         \
            const u32 took = cycles() - begin;            \
            *all += took;                                 \
            if (took > *most) *most = took;               \
        }                                                 \
    }
COST(cost_nothing, (void)0)
COST(cost_pair, EBM_PROBE_BEGIN(EMPTY); EBM_PROBE_END(EMPTY))
COST(cost_count, EBM_PROBE_COUNT(ROUNDS, 1))
COST(cost_gauge, EBM_PROBE_GAUGE(COUNTDOWN, i))

static struct { u32 calls, all, most; } sent, dropped; /* calls of EBM_PROBE_EMIT(), and their CPU cycles */

static void emit(void)
{
    const u32 before = ebm_probe.dropped, begin = cycles();
    EBM_PROBE_EMIT();
    const u32 took = cycles() - begin;
    if (ebm_probe.dropped == before) {
        ++sent.calls;
        sent.all += took;
        if (took > sent.most) sent.most = took;
    } else {
        ++dropped.calls;
        dropped.all += took;
        if (took > dropped.most) dropped.most = took;
    }
}

static void test_probe(void)
{
    u32 all[4], most[4];
    cost_nothing(&all[0], &most[0]); /* interrupts are still off */
    cost_pair(&all[1], &most[1]);
    cost_count(&all[2], &most[2]);
    cost_gauge(&all[3], &most[3]);
    const u32 least = ebm_probe.slot[EMPTY].min, longest = ebm_probe.slot[EMPTY].max;

    EBM_PROBE_INIT();
    for (u32 i = 0u; i < 100u; ++i) { /* for 5 seconds, if somebody reads or not */
        EBM_PROBE_BEGIN(PAUSE);
        delay_us(50000u);
        EBM_PROBE_END(PAUSE);
        EBM_PROBE_COUNT(ROUNDS, 1);
        EBM_PROBE_GAUGE(COUNTDOWN, 40 - (i32)i);
        emit();
    }
    const u32 lines = sent.calls, lost = dropped.calls, line = lines ? sent.all / lines : 0u, loss = lost ? dropped.all / lost : 0u;
    const u32 line_most = sent.most, loss_most = dropped.most, pause = ebm_probe_mean(PAUSE);
    while (!can_print()) {} /* the first text after the start-up waits until somebody reads */

    text("probe cost_in_cycles");
    say("begin_and_end", (all[1] - all[0] + 500u) / 1000u);
    say("at_most", most[1] - all[0] / 1000u);
    say("count", (all[2] - all[0] + 500u) / 1000u);
    say("at_most", most[2] - all[0] / 1000u);
    say("gauge", (all[3] - all[0] + 500u) / 1000u);
    say("at_most", most[3] - all[0] / 1000u);
    judge(all[1] > all[0] && most[1] < 300u && most[2] < 100u && most[3] < 100u);
    text("probe an_empty_pair_measures");
    say("from", least);
    say("to", longest);
    judge(longest < 100u);
    text("probe a_pause_of_50_ms_measures");
    say("mean", pause);
    say("should_be", 50000u * CPU_MHZ);
    judge(pause >= 50000u * CPU_MHZ && pause < 50010u * CPU_MHZ);
    text("probe emit");
    say("calls", lines + lost);
    say("lines", lines);
    say("cycles", line);
    say("at_most", line_most);
    say("dropped", lost);
    say("cycles", loss);
    say("at_most", loss_most);
    judge(lines + lost == 100u && line_most < 100u * CPU_MHZ && loss_most < 100u * CPU_MHZ); /* it never waits */

    delay_us(20000u);
    const u32 before = dropped.calls;
    for (u32 i = 0u; i < 10u; ++i) emit(); /* the port is still busy with the first */
    const u32 busy = dropped.calls - before;
    delay_us(20000u);
    text("probe ten_in_a_row");
    say("dropped", busy);
    judge(busy >= 5u && busy <= 9u);
}

/* ---- Timer ---- */

static volatile struct { u32 calls, first, last; } ticks;

static void tick(void *ctx)
{
    const u32 now = cycles();
    (void)ctx;
    if (!ticks.calls) ticks.first = now;
    ticks.last = now;
    ++ticks.calls;
}

static void longer(void *ctx)
{
    tick(ctx);
    if (ticks.calls == 5u) ebm_timer_irq_stop();
    else (void)ebm_timer_irq_start(100u * (ticks.calls + 1u), longer, ctx);
}

static void timer(u32 us, u32 ms)
{
    ticks.calls = 0u;
    const u32 begin = cycles();
    const int started = ebm_timer_irq_start(us, tick, NULL);
    delay_us(1000u * ms + us / 2u);
    ebm_timer_irq_stop();
    const u32 calls = ticks.calls, span = ticks.last - ticks.first, should = (calls - 1u) * us * CPU_MHZ;
    delay_us(2u * us);
    text("timer");
    say("us", us);
    say("calls", calls);
    say("first_to_last_in_cycles", span);
    say("should_be", should);
    say("off_by_ns", distance(span, should) * 1000u / CPU_MHZ);
    say("after_stop", ticks.calls - calls);
    const int in_time = distance(span, should) < 3u * CPU_MHZ && ticks.first - begin < (us + 10u) * CPU_MHZ;
    judge(started && in_time && calls == 1000u * ms / us && ticks.calls == calls);
}

/* On Xtensa, GCC uses the hardware loop, the sum of the multiplier, the shift register and SCOMPARE1 here. An interrupt must not change them. */
static __attribute__((noinline, noclone)) u32 work(const i16 *a, const i16 *b, u32 n, u32 turn)
{
    i32 sum = 0;
    for (u32 i = 0u; i < n; ++i) sum += a[i] * b[i];
    u32 x = (u32)sum;
    for (u32 i = 0u; i < n; ++i) x = (x << turn | x >> (32u - turn)) + (u32)a[i];
#if !defined(C3)
    u32 word = x;
    for (u32 i = 0u; i < 8u; ++i) (void)__atomic_fetch_add(&word, turn + i, __ATOMIC_RELAXED);
    x = word;
#endif
    return x;
}

static i16 left[64], right[64];
static u32 disturbed;

static void disturb(void *ctx)
{
    EBM_PROBE_BEGIN(TICK);
    tick(NULL);
    disturbed += work(right, left, 16u, 11u) != *(const u32 *)ctx;
    EBM_PROBE_END(TICK);
}

static void test_timer(void)
{
    timer(10u, 100u);
    timer(100u, 100u);
    timer(1000u, 100u);
    timer(50000u, 500u);

    ticks.calls = 0u; /* after 100, 200, 300, 400 and 500 us */
    (void)ebm_timer_irq_start(100u, longer, NULL);
    delay_us(3000u);
    text("timer set_from_inside");
    say("calls", ticks.calls);
    say("first_to_last_in_us", (ticks.last - ticks.first) / CPU_MHZ);
    judge(ticks.calls == 5u && distance(ticks.last - ticks.first, 1400u * CPU_MHZ) < 10u * CPU_MHZ);

    u32 bad = 0u, rounds = 0u;
    for (u32 i = 0u; i < 64u; ++i) left[i] = (i16)noise(), right[i] = (i16)noise();
    const u32 mine = work(left, right, 64u, 5u), its = work(right, left, 16u, 11u);
    ticks.calls = 0u;
    (void)ebm_timer_irq_start(20u, disturb, (void *)&its);
    for (const u32 begin = cycles(); cycles() - begin < SECOND; ++rounds) bad += work(left, right, 64u, 5u) != mine;
    ebm_timer_irq_stop();
    text("registers");
    say("interrupts", ticks.calls);
    say("rounds", rounds);
    say("wrong_results", bad);
    say("wrong_inside", disturbed);
    judge(ticks.calls >= 49990u && ticks.calls <= 50010u && !bad && !disturbed);

    /* What an interrupt costs: the same work with and without. */
    u32 took[2];
    bad = 0u;
    for (u32 on = 0u; on < 2u; ++on) {
        ticks.calls = 0u;
        if (on) (void)ebm_timer_irq_start(20u, tick, NULL);
        const u32 begin = cycles();
        for (u32 i = 0u; i < 500u; ++i) {
            ebm_compiler_barrier(); /* or GCC does the work only once */
            bad += work(left, right, 64u, 5u) != mine;
        }
        took[on] = cycles() - begin;
        ebm_timer_irq_stop();
    }
    const u32 calls = ticks.calls, each = calls ? (took[1] - took[0]) / calls : 0u;
    text("timer one_call_costs");
    say("calls", calls);
    say("cycles", each);
    say("ns", each * 1000u / CPU_MHZ);
    say("wrong_results", bad);
    judge(calls > 50u && !bad && each > 20u && each < 5u * CPU_MHZ);

    const int old = irq_test(); /* takes the timer and the table for itself. Afterwards ours has to work again */
    text("irq_test in_between");
    judge(old);
    timer(100u, 10u);
}

/* ---- Pins ---- */

static void count(void *ctx) { ++*(volatile u32 *)ctx; }

static volatile u32 arrived;
static void arrive(void *ctx)
{
    (void)ctx;
    arrived = cycles() | 1u;
}

static void edges(u32 pin)
{
    static volatile u32 calls;
    for (u32 edge = EBM_IRQ_RISING; edge <= EBM_IRQ_ANYEDGE; ++edge) {
        calls = 0u; /* attaching alone is not a change either */
        const int attached = ebm_gpio_irq_attach(pin, edge, count, (void *)&calls);
        delay_us(20u);
        for (u32 i = 0u; i < 1000u; ++i) {
            ebm_gpio_write(pin, 1);
            wait_ns(3000u + noise() % 5000u);
            ebm_gpio_write(pin, 0);
            wait_ns(3000u + noise() % 5000u);
        }
        text("pin");
        say("gpio", pin);
        text(edge == EBM_IRQ_RISING ? " rising" : edge == EBM_IRQ_FALLING ? " falling" : " both");
        say("pulses", 1000u);
        say("calls", calls);
        judge(attached && calls == (edge == EBM_IRQ_ANYEDGE ? 2000u : 1000u));
    }
    for (int rest = 0; rest < 2; ++rest) { /* the shortest pulses that the CPU can make. They are over before the function runs */
        ebm_gpio_write(pin, rest);
        delay_us(10u);
        calls = 0u;
        for (u32 i = 0u; i < 1000u; ++i) {
            ebm_gpio_write(pin, !rest);
            ebm_gpio_write(pin, rest);
            delay_us(10u);
        }
        text("pin");
        say("gpio", pin);
        text(rest ? " short_lows" : " short_highs");
        say("pulses", 1000u);
        say("calls", calls);
        judge(calls == 2000u);
    }
    ebm_gpio_irq_detach(pin);
    calls = 0u;
    for (u32 i = 0u; i < 10u; ++i) {
        ebm_gpio_write(pin, i & 1u);
        delay_us(10u);
    }
    text("pin");
    say("gpio", pin);
    text(" detached");
    say("calls", calls);
    judge(!calls);
    ebm_gpio_write(pin, 0);
}

static void test_pins(void)
{
    static volatile u32 a, b;
    ebm_gpio_simple_out(LOW, 0);
    ebm_gpio_simple_out(HIGH, 0);
    edges(LOW);
    edges(HIGH);

    /* Both at random moments, and the timer as well. */
    (void)ebm_gpio_irq_attach(LOW, EBM_IRQ_ANYEDGE, count, (void *)&a);
    (void)ebm_gpio_irq_attach(HIGH, EBM_IRQ_ANYEDGE, count, (void *)&b);
    (void)ebm_timer_irq_start(23u, tick, NULL);
    for (u32 i = 1u; i <= 20000u; ++i) {
        ebm_gpio_write(LOW, i & 1u);
        wait_ns(noise() % 3000u);
        ebm_gpio_write(HIGH, i & 1u);
        wait_ns(10000u + noise() % 3000u); /* room for both pins and the timer */
    }
    ebm_timer_irq_stop();
    text("pins two_and_the_timer");
    say("changes_each", 20000u);
    say("calls", a);
    say("calls", b);
    judge(a == 20000u && b == 20000u);

    a = 0u;
    const u32 before = ebm_irq_off();
    ebm_gpio_write(LOW, 1);
    delay_us(20u);
    const u32 meanwhile = a;
    ebm_irq_on(before);
    delay_us(5u);
    text("pin while_interrupts_are_off");
    say("calls", meanwhile);
    say("afterwards", a);
    judge(!meanwhile && a == 1u);

    /* From the change of the pin to the first line of the function, and until the program goes on. */
    u32 first = ~0u, last = 0u, back = 0u;
    (void)ebm_gpio_irq_attach(LOW, EBM_IRQ_FALLING, arrive, NULL);
    for (u32 i = 0u; i < 1000u; ++i) {
        ebm_gpio_write(LOW, 1);
        wait_ns(5000u + noise() % 1000u);
        arrived = 0u;
        const u32 begin = cycles();
        ebm_gpio_write(LOW, 0);
        while (!arrived && cycles() - begin < SECOND / 100u) {}
        const u32 end = cycles(), late = arrived - begin;
        if (late < first) first = late;
        if (late > last) last = late;
        if (end - begin > back) back = end - begin;
    }
    text("pin function_begins_after_ns");
    say("from", first * 1000u / CPU_MHZ);
    say("to", last * 1000u / CPU_MHZ);
    say("program_goes_on_after", back * 1000u / CPU_MHZ);
    judge(back < 10u * CPU_MHZ);
    ebm_gpio_irq_detach(LOW);
    ebm_gpio_irq_detach(HIGH);
    ebm_gpio_out_enable(LOW, 0);
    ebm_gpio_out_enable(HIGH, 0);
}

#if defined(S3)
/* The chip starts a program in RAM with GPIO38 to 40 as outputs for USB. A driver that only listens to one of them has to change that. */
static void test_usb_pins(void)
{
    static volatile u32 calls;
    const int before = follows(38u) + follows(39u) + follows(40u);
    const int irq = ebm_gpio_irq_attach(38u, EBM_IRQ_RISING, count, (void *)&calls) && follows(38u) && calls == 1u;
    ebm_gpio_irq_detach(38u);
    const int uart = ebm_uart_init(-1, 39, 9600u) && follows(39u);
    ebm_uart_deinit();
    const int spi = ebm_spi_init(SCK, DATA, 40, CS, 1000000u, 0u) && follows(40u);
    ebm_spi_deinit();
    text("pins 38_to_40");
    say("free_at_first", (u32)before);
    say("then_with_irq", (u32)irq);
    say("with_uart", (u32)uart);
    say("with_spi", (u32)spi);
    judge(!before && irq && uart && spi);
}
#endif

/* ---- Serial port ---- */

static u8 pattern(u32 i) { return (u8)(i * 2654435761u >> 24); }

/* It hears itself. */
static void serial(u32 baud, u32 n, const char *beside)
{
    const u32 real = ebm_uart_init(DATA, DATA, baud), each = 10u * SECOND / real, limit = n * each + SECOND / 10u;
    u32 to = 0u, from = 0u, bad = 0u;
    u8 some[32];
    const u32 begin = cycles();
    while (from < n && cycles() - begin < limit) {
        u32 k = 0u;
        for (; k < sizeof some && to + k < n; ++k) some[k] = pattern(to + k);
        to += ebm_uart_write(some, k);
        while ((k = ebm_uart_read(some, sizeof some)) != 0u) for (u32 i = 0u; i < k; ++i) bad += some[i] != pattern(from++);
    }
    ebm_uart_flush();
    const u32 took = cycles() - begin;
    text("uart");
    text(beside);
    say("baud", baud);
    say("real", real);
    say("bytes", from);
    say("wrong_bytes", bad);
    say("us", took / CPU_MHZ);
    say("should_be", n * each / CPU_MHZ);
    const u32 should = n * each, slack = should / 200u; /* 10 bits for each byte */
    judge(from == n && !bad && took >= should - slack && took < should + slack + each + 20u * CPU_MHZ);
}

/* Another serial port with 9,600 baud, played by the CPU on a plain pin. */
#define ONE_BIT (SECOND / 9600u)

static u32 hear(u32 pin) /* looks in the middle of each of the 10 bits. The first one is the start bit */
{
    u32 bits = 0u;
    for (const u32 wait = cycles(); ebm_gpio_read(pin) && cycles() - wait < SECOND / 100u;) {}
    const u32 begin = cycles();
    for (u32 i = 0u; i < 10u; ++i) {
        while (cycles() - begin < ONE_BIT * i + ONE_BIT / 2u) {}
        bits |= (u32)ebm_gpio_read(pin) << i;
    }
    return bits;
}

static void tell(u32 pin, u32 byte)
{
    const u32 bits = byte << 1 | 1u << 9, begin = cycles();
    for (u32 i = 0u; i < 10u; ++i) {
        ebm_gpio_write(pin, bits >> i & 1u);
        while (cycles() - begin < ONE_BIT * (i + 1u)) {}
    }
}

static u32 fetched, fetched_wrong;
static void fetch(void *ctx)
{
    u8 some[64];
    const u32 n = ebm_uart_read(some, sizeof some);
    (void)ctx;
    for (u32 i = 0u; i < n; ++i) fetched_wrong += some[i] != pattern(fetched++);
}

/* It has to return after the byte has left, and soon after that. */
static void flush_of_one_byte(u32 baud)
{
    const u32 real = ebm_uart_init(DATA, DATA, baud), each = 10u * SECOND / real;
    u32 least = ~0u, most = 0u, at_once = 0u, right = 0u;
    for (u32 i = 0u; i < 5u; ++i) {
        const u8 y = pattern(i);
        u8 x;
        (void)ebm_uart_write(&y, 1u);
        const u32 begin = cycles();
        ebm_uart_flush();
        const u32 took = cycles() - begin;
        at_once += ebm_uart_avail() == 1u;
        delay_us(20u + each / CPU_MHZ);
        right += ebm_uart_avail() == 1u && ebm_uart_read(&x, 1u) == 1u && x == y;
        if (took < least) least = took;
        if (took > most) most = took;
    }
    text("uart flush_of_one_byte");
    say("baud", baud);
    say("us_from", least / CPU_MHZ);
    say("to", most / CPU_MHZ);
    say("should_be", each / CPU_MHZ);
    say("there_at_once", at_once);
    say("right", right);
    judge(right == 5u && least >= each - each / 200u && most < each + each / 200u + 40u * CPU_MHZ);
}

/* Sends n bytes and fetches them only then. Returns how many were there. */
static u32 fetched_late(u32 n, u32 *bad)
{
    u8 x;
    for (u32 i = 0u; i < n; ++i) {
        x = pattern(i);
        (void)ebm_uart_write(&x, 1u);
    }
    ebm_uart_flush();
    delay_us(20u);
    const u32 there = ebm_uart_avail();
    for (u32 i = 0u; i < there; ++i) *bad += ebm_uart_read(&x, 1u) != 1u || x != pattern(i);
    return there;
}

/* Is the port as good as new? 200 bytes one by one are more than once around the chip's memory. Then it has to keep 128 bytes, and lose 129. */
static int good_as_new(u32 bad)
{
    const u32 lost = ebm_uart_lost();
    u32 right = 0u;
    for (u32 i = 0u; i < 200u; ++i) {
        const u8 y = pattern(1000u + i);
        u8 x;
        (void)ebm_uart_write(&y, 1u);
        ebm_uart_flush();
        delay_us(20u);
        right += ebm_uart_avail() == 1u && ebm_uart_read(&x, 1u) == 1u && x == y && !ebm_uart_avail();
    }
    const u32 all = fetched_late(128u, &bad), none = fetched_late(129u, &bad);
    say("then_one_by_one", right);
    say("of_128", all);
    say("of_129", none);
    say("wrong_bytes", bad);
    return right == 200u && all == 128u && !none && !bad && ebm_uart_lost() == lost + 1u;
}

/* A start has to drop what nobody has fetched, and what was not sent yet. */
static void started_again(u32 baud, u32 unread, u32 unsent)
{
    static const u8 old[128];
    (void)ebm_uart_init(DATA, DATA, baud);
    (void)ebm_uart_write(old, unread);
    ebm_uart_flush();
    delay_us(20u);
    const u32 there = ebm_uart_avail();
    (void)ebm_uart_write(old, unsent);
    const u32 begin = cycles();
    (void)ebm_uart_init(DATA, DATA, 115200u);
    const u32 took = (cycles() - begin) / CPU_MHZ, left = ebm_uart_avail();
    text("uart started_again");
    say("after_baud", baud);
    say("unread", there);
    say("unsent", unsent);
    say("in_us", took);
    say("left", left);
    const int good = good_as_new(0u);
    judge(good && there == unread && !left);
}

/* The chip keeps 128 bytes. If one more comes, all of them have to be gone, and everything after that right. */
static void nobody_fetches(u32 n)
{
    u32 bad = 0u;
    (void)ebm_uart_init(DATA, DATA, 115200u);
    const u32 kept = fetched_late(n, &bad), lost = ebm_uart_lost();
    text("uart nobody_fetches");
    say("sent", n);
    say("kept", kept);
    say("lost", lost);
    const int good = good_as_new(bad);
    judge(good && kept == (n > 128u ? 0u : 128u) && lost == (n > 128u));
}

/* The program comes too late, and the other side goes on sending. The bytes count up, so it shows which ones are missing. */
static void late_in_a_stream(u32 baud)
{
    u8 some[32];
    u32 to = 0u, from = 0u, breaks = 0u, k, first = 0u, next = 0u;
    const u32 n = 3000u, limit = n * (10u * SECOND / baud) + SECOND / 10u;
    (void)ebm_uart_init(DATA, DATA, baud);
    const u32 begin = cycles();
    for (; to < 400u; ++to) {
        some[0] = (u8)to;
        (void)ebm_uart_write(some, 1u);
    }
    while (cycles() - begin < limit) {
        for (k = 0u; k < 8u && to < n; ++k, ++to) {
            some[0] = (u8)to;
            (void)ebm_uart_write(some, 1u);
        }
        k = ebm_uart_read(some, sizeof some);
        for (u32 i = 0u; i < k; ++i, ++from) {
            if (!from) first = next = some[i];
            breaks += some[i] != (u8)next++;
        }
    }
    text("uart late_in_a_stream");
    say("baud", baud);
    say("sent", n);
    say("received", from);
    say("lost", ebm_uart_lost());
    say("breaks", breaks);
    judge(ebm_uart_lost() == 1u && from > n - 400u && from < n - 128u && !breaks && first == (u8)(n - from));
}

/* Too late, and while bytes keep coming in, maybe once more. If the chip's count did not fit after the first time, the second one would show a bit
 * too late: then there are only a few bytes, and nobody knows that 128 are missing. */
static void late_twice(void)
{
    u8 some[128];
    u32 once = 0u, twice = 0u, bad = 0u;
    for (u32 n = 300u; n < 500u; ++n) {
        (void)ebm_uart_init(DATA, DATA, 5000000u);
        for (u32 i = 0u; i < n; ++i) {
            some[0] = (u8)i;
            (void)ebm_uart_write(some, 1u);
            if (i == 299u) (void)ebm_uart_avail(); /* at least 170 have come in */
        }
        ebm_uart_flush();
        delay_us(20u);
        const u32 there = ebm_uart_read(some, sizeof some), lost = ebm_uart_lost();
        u32 right = 0u;
        for (u32 i = 0u; i < there; ++i) right += some[i] == (u8)(n - there + i);
        once += lost == 1u && there > 50u && right == there;
        twice += lost == 2u && !there;
        bad += !(lost == 1u && there > 50u && right == there) && !(lost == 2u && !there);
    }
    text("uart late_twice");
    say("tries", 200u);
    say("lost_once", once);
    say("lost_twice", twice);
    say("wrong", bad);
    judge(once && twice && !bad);
}

static void test_uart(void)
{
    static u8 many[200];
    serial(300u, 10u, "");
    serial(9600u, 200u, "");
    serial(115200u, 2000u, "");
    serial(921600u, 4000u, "");
    serial(5000000u, 4000u, "");
    (void)ebm_timer_irq_start(20u, tick, NULL); /* by Espressif's list, one that hits a read can stop the classic ESP32 for good */
    serial(921600u, 50000u, " with_50000_interrupts_per_second");
    ebm_timer_irq_stop();

    u8 x = 0u;
    u32 bad_out = 0u, bad_in = 0u;
    (void)ebm_uart_init(DATA, -1, 9600u);
    for (u32 byte = 0u; byte < 256u; ++byte) {
        x = (u8)byte;
        (void)ebm_uart_write(&x, 1u);
        bad_out += hear(DATA) != (byte << 1 | 1u << 9);
        ebm_uart_flush();
    }
    (void)ebm_uart_init(-1, OTHER, 9600u);
    ebm_gpio_write(OTHER, 1);
    ebm_gpio_route_out(OTHER, EBM_GPIO_SIMPLE, 1);
    ebm_gpio_out_enable(OTHER, 1);
    for (u32 byte = 0u; byte < 256u; ++byte) {
        tell(OTHER, byte);
        delay_us(100u);
        bad_in += ebm_uart_avail() != 1u || ebm_uart_read(&x, 1u) != 1u || x != byte;
    }
    ebm_gpio_out_enable(OTHER, 0);
    text("uart with_another_port");
    say("bytes_each_way", 256u);
    say("wrong_out", bad_out);
    say("wrong_in", bad_in);
    judge(!bad_out && !bad_in);

    (void)ebm_uart_init(DATA, DATA, 115200u); /* the timer fetches while the program only sends */
    (void)ebm_timer_irq_start(1000u, fetch, NULL);
    for (u32 i = 0u; i < 1000u; ++i) {
        x = pattern(i);
        (void)ebm_uart_write(&x, 1u);
    }
    ebm_uart_flush();
    delay_us(2000u);
    ebm_timer_irq_stop();
    text("uart fetched_by_the_timer");
    say("bytes", fetched);
    say("wrong_bytes", fetched_wrong);
    judge(fetched == 1000u && !fetched_wrong);

    (void)ebm_uart_init(DATA, -1, 9600u);
    u32 until[2];
    /* The chip takes 120 bytes at once. With more, the program waits. With 200, until 80 of them have left the chip's memory. It takes each one out
     * about half a byte early, so that is after 78.5 bytes of 1,042 us. */
    for (u32 k = 0u; k < 2u; ++k) {
        const u32 start = cycles();
        (void)ebm_uart_write(many, k ? sizeof many : 120u);
        until[k] = (cycles() - start) / CPU_MHZ;
        ebm_uart_flush();
    }
    text("uart write_returns_after_us");
    say("of_120_bytes", until[0]);
    say("of_200", until[1]);
    judge(until[0] < 100u && until[1] > 81250u && until[1] < 82292u);

    flush_of_one_byte(300u);
    flush_of_one_byte(9600u);
    flush_of_one_byte(115200u);
    flush_of_one_byte(921600u);
    flush_of_one_byte(5000000u);
    started_again(300u, 1u, 5u);
    started_again(9600u, 3u, 1u);
    started_again(115200u, 0u, 1u);
    started_again(115200u, 127u, 99u);
    started_again(5000000u, 5u, 120u);
    static const u16 unread[] = { 128u, 129u, 200u, 256u, 300u };
    for (u32 k = 0u; k < 5u; ++k) nobody_fetches(unread[k]);
    late_in_a_stream(115200u);
    late_in_a_stream(5000000u);
    late_twice();

    (void)ebm_uart_init(DATA, OTHER, 115200u); /* the other way round: nothing connects the two pins */
    for (u32 i = 0u; i < 100u; ++i) {
        x = pattern(i);
        (void)ebm_uart_write(&x, 1u);
    }
    ebm_uart_flush();
    delay_us(200u);
    text("uart not_connected");
    say("sent", 100u);
    say("received", ebm_uart_avail());
    judge(!ebm_uart_avail());
    ebm_uart_deinit();
}

/* ---- SPI ---- */

#if !defined(LX6)
static u8 data[2000], back[2000];

/* 64 bytes at this clock. Returns the CPU cycles that they take, with what the program itself takes for them. */
static u32 block(u32 hz, u32 mode, u32 *real)
{
    *real = ebm_spi_init(SCK, DATA, DATA, CS, hz, mode);
    const u32 begin = cycles();
    (void)ebm_spi_xfer(data, back, 64u);
    return cycles() - begin;
}

/* It hears itself. */
static void spi(u32 hz, u32 mode)
{
    static const u16 lengths[] = { 1u, 3u, 64u, 65u, 2000u };
    u32 bad = 0u, all = 0u, real, fastest;
    const u32 at_80 = block(80000000u, mode, &fastest), longer_by = block(hz, mode, &real) - at_80; /* the program takes the same for both */
    const u32 should = 512u * (SECOND / 1000u) / (real / 1000u) - 512u * CPU_MHZ / 80u;
    for (u32 k = 0u; k < 5u; ++k) {
        for (u32 i = 0u; i < lengths[k]; ++i) back[i] = (u8)~data[i];
        EBM_PROBE_BEGIN(TRANSFER);
        const int done = ebm_spi_xfer(data, back, lengths[k]);
        EBM_PROBE_END(TRANSFER);
        for (u32 i = 0u; i < lengths[k]; ++i) bad += !done || back[i] != data[i];
        all += lengths[k];
    }
    text("spi");
    say("hz", hz);
    say("real", real);
    say("mode", mode);
    say("bytes", all);
    say("wrong_bytes", bad);
    say("cycles_more_than_at_80_mhz", longer_by);
    say("should_be", should);
    if (hz > 40000000u) newline(); /* the header does not promise that */
    else judge(real <= hz && fastest == 80000000u && !bad && distance(longer_by, should) < should / 100u + CPU_MHZ / 2u);
}

/* A chip that follows the clock in its own mode, played by the CPU on plain pins. */
static volatile struct { u32 mode, bits, chosen; u8 heard[150]; } chip;

static u8 answer(u32 n) { return (u8)(n * 37u + 11u); }

static void show(void)
{
    ebm_gpio_write(OTHER, answer(chip.bits / 8u) >> (7u - chip.bits % 8u) & 1);
}

static void chosen(void *ctx)
{
    (void)ctx;
    ++chip.chosen;
    chip.bits = 0u;
    if (!(chip.mode & 1u)) show();
}

static void clocked(void *ctx)
{
    (void)ctx;
    const u32 leading = (u32)ebm_gpio_read(SCK) != chip.mode >> 1;
    if (leading == (chip.mode & 1u)) {
        show();
        return;
    }
    if (chip.bits < 8u * sizeof chip.heard) chip.heard[chip.bits / 8u] = (u8)(chip.heard[chip.bits / 8u] << 1 | ebm_gpio_read(DATA));
    ++chip.bits;
}

static void with_chip(u32 mode)
{
    u32 bad_out = 0u, bad_in = 0u;
    const u32 real = ebm_spi_init(SCK, DATA, OTHER, CS, 78125u, mode), rest = (u32)ebm_gpio_read(SCK);
    ebm_gpio_route_out(OTHER, EBM_GPIO_SIMPLE, 1);
    ebm_gpio_out_enable(OTHER, 1);
    chip.mode = mode;
    chip.chosen = 0u;
    (void)ebm_gpio_irq_attach(CS, EBM_IRQ_FALLING, chosen, NULL);
    (void)ebm_gpio_irq_attach(SCK, EBM_IRQ_ANYEDGE, clocked, NULL);
    const int done = ebm_spi_xfer(data, back, sizeof chip.heard);
    ebm_gpio_irq_detach(SCK);
    ebm_gpio_irq_detach(CS);
    ebm_gpio_out_enable(OTHER, 0);
    for (u32 i = 0u; i < sizeof chip.heard; ++i) bad_out += chip.heard[i] != data[i], bad_in += back[i] != answer(i);
    text("spi with_a_chip");
    say("mode", mode);
    say("clock_rests_at", rest);
    say("real", real);
    say("chosen", chip.chosen);
    say("bits", chip.bits);
    say("wrong_out", bad_out);
    say("wrong_in", bad_in);
    judge(done && rest == mode >> 1 && chip.chosen == 1u && chip.bits == 8u * sizeof chip.heard && !bad_out && !bad_in);
}

static void test_spi(void)
{
    static const u32 rates[] = { 10000000u, 20000000u, 30000000u, 40000000u, 80000000u };
    for (u32 i = 0u; i < sizeof data; ++i) data[i] = (u8)noise();
    for (u32 mode = 0u; mode < 4u; ++mode) spi(1000000u, mode);
    for (u32 i = 0u; i < 5u; ++i) spi(rates[i], i & 1u ? 3u : 0u);
    for (u32 mode = 0u; mode < 4u; ++mode) with_chip(mode);

    u32 ones = 0u, same = 0u, in_place = 0u;
    (void)ebm_spi_init(SCK, DATA, DATA, CS, 40000000u, 0u);
    const u32 begin = cycles();
    (void)ebm_spi_xfer(data, back, sizeof data);
    const u32 took = cycles() - begin;
    text("spi at_40_mhz");
    say("bytes", sizeof data);
    say("us", took / CPU_MHZ);
    say("on_the_wire", sizeof data / 5u);
    judge(took / CPU_MHZ >= sizeof data / 5u);

    (void)ebm_spi_init(SCK, DATA, DATA, -1, 10000000u, 0u);
    (void)ebm_spi_xfer(NULL, back, 100u);
    for (u32 i = 0u; i < 100u; ++i) ones += back[i] == 0xffu;
    for (u32 i = 0u; i < 100u; ++i) back[i] = data[i];
    (void)ebm_spi_xfer(back, back, 100u);
    for (u32 i = 0u; i < 100u; ++i) in_place += back[i] == data[i];
    text("spi null_sends_ones");
    say("bytes", ones);
    say("in_place", in_place);
    judge(ones == 100u && in_place == 100u);

    (void)ebm_spi_init(SCK, DATA, OTHER, CS, 10000000u, 0u); /* the other way round: nothing connects the two pins */
    (void)ebm_spi_xfer(data, back, sizeof data);
    ones = 0u;
    for (u32 i = 0u; i < sizeof data; ++i) ones += back[i] == 0xffu, same += back[i] == data[i];
    text("spi not_connected");
    say("bytes", sizeof data);
    say("read_as_ff", ones);
    say("same_as_sent", same);
    judge(ones == sizeof data && same < 50u);
    ebm_spi_deinit();
}
#endif

int main(void)
{
    test_probe();
    line("cpu_mhz", CPU_MHZ);
    if (!all_free()) {
        text("Something is connected, so no pin was driven");
        newline();
        line("ok", 0u);
        line("DONE", 0u);
        return 0;
    }
    test_timer();
    test_pins();
#if defined(S3)
    test_usb_pins();
#endif
    test_uart();
#if !defined(LX6)
    test_spi();
#endif
    for (u32 i = 0u; i < 3u; ++i) { /* everything once more */
        while (!can_print()) {}
        EBM_PROBE_EMIT();
    }
    while (!can_print()) {}
    text("wrong");
    say("lines", wrong);
    newline();
    line("ok", !wrong);
    line("DONE", 0u);
    return 0;
}
