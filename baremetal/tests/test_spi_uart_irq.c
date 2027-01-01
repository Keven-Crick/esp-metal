/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* drivers/ebm_irq.c, ebm_uart.c, ebm_spi.c and ebm_probe.h as they are, on a model of the chip. Built once each with -DS3, -DC3 and -DLX6.
 * Time passes with every access to a register, and an interrupt can come at any of them. What counts is what reaches the pins: an SPI chip follows
 * the clock in its own mode, and bytes arrive and leave at the rate that the registers give. The errors of the classic ESP32 are in the model too. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* The types of the PC, but everything else as on the chip. */
#include "../drivers/ebm_types.h"
#include "../drivers/ebm_irq.h"
#include "../drivers/ebm_uart.h"
#undef EBM_HOST
#undef EBM_REG
#include "../core/ebm.h"
#undef REG
static volatile u32 *port(u32 address);
#define EBM_REG(address) (*port(address))

/* The CPU, in place of the assembly in ebm_irq.c. */
static void take_table(u32 line);
static u32 waiting(void);

#define usable irq_usable
#include "../drivers/ebm_irq.c"
#undef usable
#undef CLOCK_GATE
#undef RESET
#define usable uart_usable
#define ready uart_ready
#define take uart_take
#include "../drivers/ebm_uart.c"
#undef usable
#undef ready
#undef take
#undef CLOCK_GATE
#undef RESET
#undef SOURCE_HZ
#if !defined(LX6)
#include "../drivers/ebm_spi.c"
#undef CLOCK_GATE
#undef RESET
#undef SOURCE_HZ
#endif

/* ebm_probe.h without and then with -DEBM_PROBE. */
#include "../drivers/ebm_probe.h"
static u32 computed;
static int only_for_the_probe(void) { return (int)++computed; } /* without -DEBM_PROBE, nobody calls this. It has to compile all the same */
static void switched_off(void)
{
    const u32 only_this_too = 1u;
    EBM_PROBE_INIT();
    EBM_PROBE_BEGIN(only_for_the_probe());
    EBM_PROBE_END(only_for_the_probe());
    EBM_PROBE_COUNT(only_for_the_probe(), only_this_too);
    EBM_PROBE_GAUGE(1, only_for_the_probe());
    EBM_PROBE_EMIT();
}
#undef EBM_PROBE_H
#undef EBM_PROBE_INIT
#undef EBM_PROBE_BEGIN
#undef EBM_PROBE_END
#undef EBM_PROBE_COUNT
#undef EBM_PROBE_GAUGE
#undef EBM_PROBE_EMIT
#define EBM_PROBE
#include "../drivers/ebm_probe.h"

#define PINS (EBM_GPIO_MAX + 1u)
#define CPU_HZ (CPU_MHZ * 1e6)
#define BUS_HZ (CPU_MHZ == 40 ? 40e6 : 80e6)
#if defined(LX6)
enum { TIMER_AT = 0x3ff5f000, TIMER_ENABLE_AT = 0x3ff5f098, TIMER_CLEAR_AT = 0x3ff5f0a4, TIMER_ROUTE_AT = 0x3ff0013c, PIN_ROUTE_AT = 0x3ff0015c,
       CLOCK_AT = 0x3ff000c0, RESET_AT = 0x3ff000c4, UART_AT = 0x3ff50000, PAUSES_AT = 0x3ff50040, FIRST_CORE = 1 << 15 };
#else
enum { TIMER_AT = 0x6001f000, TIMER_ENABLE_AT = 0x6001f070, TIMER_CLEAR_AT = 0x6001f07c, PIN_ROUTE_AT = 0x600c2040, UART_AT = 0x60010000,
       PAUSES_AT = 0x60010048,
       SPI_AT = 0x60024000, FIRST_CORE = 1 << 13 };
#if defined(S3)
enum { TIMER_ROUTE_AT = 0x600c20c8, CLOCK_AT = 0x600c0018, RESET_AT = 0x600c0020 };
#else
enum { TIMER_ROUTE_AT = 0x600c2080, CLOCK_AT = 0x600c0010, RESET_AT = 0x600c0018 };
#endif
#endif
#if defined(C3)
enum { CLOSED = 0, INSIDE = 0 };
static const char usable_pins[] = "***********         **";                            /* GPIO0 to 21 */
#define BOTH usable_pins
#elif defined(S3)
enum { CLOSED = 15, INSIDE = 2 };
static const char usable_pins[] = "*******************  *           ****************"; /* GPIO0 to 48 */
#define BOTH usable_pins
#else
enum { CLOSED = 15, INSIDE = 2 };
static const char usable_pins[] = "* * **      ******** *** ***    ********";          /* GPIO0 to 39 */
static const char BOTH[] =        "* * **      ******** *** ***    **      ";
#endif

/* ---- Registers. What a write does shows at the next access. ---- */
#define CELLS 1024u
static struct { u32 at, value; } cells[CELLS];
static u32 last_at, last_value, again; /* again: so often in a row the program has looked at the same one or two registers, and written nothing */
static u64 now;         /* in CPU cycles */
static u32 state = CLOSED, table; /* of the CPU: whether interrupts can come, and whether they have somewhere to go */

static u32 *cell(u32 at)
{
    u32 i = at / 4u % CELLS;
    while (cells[i].at && cells[i].at != at) i = (i + 1u) % CELLS;
    cells[i].at = at;
    return &cells[i].value;
}

/* ---- Pins ---- */
static u32 latch[2], enabled[2], hits[2], watched[2];
static int outside[PINS]; /* what is connected: 0, 1, or -1 for nothing */
#if !defined(LX6)
static int spi_clock, spi_data;
#endif

static int bit_of(const u32 *words, u32 pin) { return words[pin / 32u] >> pin % 32u & 1u; }

/* As a program in RAM finds it. The S3 then drives GPIO38 to 40 for its USB part. The output bits are set, and clearing them changes nothing. That
 * was measured on a real one. */
enum { USB_LOW = 58, USB_HIGH = 57, USB_ALSO_HIGH = 55 };
static void as_started(u32 pin)
{
    u32 route = EBM_GPIO_SIMPLE;
    enabled[pin / 32u] &= ~(1u << pin % 32u);
#if defined(S3)
    static const u8 usb[3] = { USB_LOW, USB_HIGH, USB_ALSO_HIGH };
    if (pin - 38u < 3u) route = usb[pin - 38u], enabled[1] |= 1u << pin % 32u;
#endif
    *cell(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) = route;
}

static u32 route_of(u32 pin) { return *cell(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin); }

static int driven(u32 pin) /* by the chip */
{
    return route_of(pin) & EBM_GPIO_OEN_SEL || route_of(pin) == EBM_GPIO_SIMPLE ? bit_of(enabled, pin) : 1;
}

static int pad(u32 pin)
{
    const u32 route = route_of(pin), set = *cell(ebm_iomux_reg_addr(pin));
    if (driven(pin)) {
        assert(outside[pin] < 0); /* or two would drive it */
        if (!(route & EBM_GPIO_OEN_SEL)) return route != USB_LOW;
        assert((set & 7u << 12) == EBM_IOMUX_GPIO_FN);
        const u32 signal = route & ~EBM_GPIO_OEN_SEL;
        if (signal == EBM_GPIO_SIMPLE) return bit_of(latch, pin);
        if (signal == (u32)SIGNAL) return 1; /* the serial port: its bytes are not simulated bit by bit */
#if !defined(LX6)
        if (signal == (u32)SCK_SIGNAL) return spi_clock;
        if (signal == (u32)MOSI_SIGNAL) return spi_data;
#endif
        assert(!"something else drives this pin");
    }
    return outside[pin] >= 0 ? outside[pin] : (int)(set >> 8 & 1u); /* the pull-up */
}

static int analog(u32 pin)
{
#if defined(S3)
    return pin <= 21u && *cell(0x60008484u + 4u * pin) & EBM_BIT(19);
#elif defined(LX6)
    static const struct { u32 reg, bit; } mux[PINS] = { [25] = { 0x3ff48484u, 10u }, [26] = { 0x3ff48488u, 10u }, [32] = { 0x3ff4848cu, 17u },
        [33] = { 0x3ff4848cu, 18u }, [34] = { 0x3ff48480u, 29u }, [35] = { 0x3ff48480u, 28u }, [36] = { 0x3ff4847cu, 27u }, [37] = { 0x3ff4847cu, 26u },
        [38] = { 0x3ff4847cu, 25u }, [39] = { 0x3ff4847cu, 24u } };
    return mux[pin].reg && *cell(mux[pin].reg) >> mux[pin].bit & 1u;
#else
    (void)pin;
    return 0;
#endif
}

static int seen(u32 pin) /* by the digital part of the chip */
{
    return *cell(ebm_iomux_reg_addr(pin)) & EBM_BIT(9) && !analog(pin) && pad(pin);
}

static int input_pin(u32 signal) /* or -1 for always high */
{
    const u32 from = *cell(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * signal);
    assert(from & EBM_GPIO_IN_SEL_EN);
    if ((from & EBM_GPIO_IN_MASK) == EBM_GPIO_CONST_1) return -1;
    return (int)(from & EBM_GPIO_IN_MASK);
}

/* ---- The timer ---- */
static u64 from_zero, armed;
static u32 alarmed;

static u64 timer_due(void)
{
    const u32 set = *cell(TIMER_AT);
    if (!(set & RUN) || !(set & ALARM)) return ~0ull;
    const u32 divider = set >> 13 & 0xffffu;
    assert(divider >= 7u && set & EBM_BIT(30) && set & EBM_BIT(29)); /* below 7, a real chip starts over too late */
    const u64 due = from_zero + (u64)*cell(TIMER_AT + 0x10u) * (u64)(divider * CPU_HZ / BUS_HZ);
    return due > armed ? due : armed;
}

/* ---- The serial port ---- */
/* As it was measured on real ones: a byte leaves the memory after 3 steps of the port's clock, and after 8 the sender shows that it is busy. In
 * between, it is in neither. Times are 0 if nothing is due. */
static struct { u8 byte[128], now; u32 from, to, count; u64 taken, begin, until, rest; } out; /* rest: no new byte begins before that */
static struct { u8 byte[128]; u32 from, to, count; } in; /* from, to: where the next byte is read and written */
static struct { u8 byte; u64 at; } mail[400]; /* from outside */
static u32 mails, fetched, mail_pin, most;
static u8 sent[5000];
static u32 sents;
static u64 sent_at;

#if defined(LX6)
enum { FORMAT = 0x0800001c }; /* 8 data bits, no parity, 1 stop bit, and what else is set after a reset */
#else
enum { FORMAT = 0x1000001c };
#endif

static double step(void) /* of the port's own clock, in CPU cycles */
{
#if defined(LX6)
    return CPU_HZ / BUS_HZ;
#else
    return CPU_HZ / BUS_HZ * ((*cell(UART_AT + 0x78u) >> 12 & 255u) + 1u);
#endif
}

static double cycles_per_byte(void)
{
    const u32 by = *cell(UART_AT + 0x14u);
    assert(*cell(UART_AT + 0x20u) == FORMAT);
#if !defined(LX6)
    const u32 set = *cell(UART_AT + 0x78u);
    assert((set >> 20 & 3u) == 1u && set >> 22 & 1u && set >> 24 == 3u && !(set & EBM_BIT(23)) && !(by & 0xff00f000u));
#endif
    return 10.0 * step() * ((by & 0xfffffu) + (by >> 20 & 15u) / 16.0);
}

static int uart_on(void)
{
    return *cell(CLOCK_AT) & EBM_BIT(5) && *cell(CLOCK_AT) & EBM_BIT(24) && !(*cell(RESET_AT) & (EBM_BIT(5) | EBM_BIT(24))) && *cell(UART_AT + 0x14u);
}

/* As three real chips did it: if 128 are there, the next one takes the place of the oldest, and the count stays. */
static void receive(u8 byte)
{
    in.byte[in.to] = byte;
    in.to = (in.to + 1u) % 128u;
    if (in.count < 128u) ++in.count;
    else *cell(UART_AT + 4u) |= OVERFLOW;
}

static void take_out(void)
{
    out.now = out.byte[out.from];
    out.from = (out.from + 1u) % 128u;
    out.count -= out.count > 0u;
}

static int sender_busy(void) { return (out.until && now >= out.begin) || now < out.rest; }

static u64 uart_due(void)
{
    u64 due = out.taken ? out.taken : out.until ? out.until : ~0ull;
    if (fetched < mails && mail[fetched].at < due) due = mail[fetched].at;
    return due;
}

static void uart_run(void)
{
    if (out.taken && now >= out.taken) {
        take_out();
        out.taken = 0u;
    }
    if (out.until && now >= out.until) { /* the byte has left */
        const u8 byte = out.now;
        sent_at = out.until;
        sent[sents++ % sizeof sent] = byte;
        const int pin = input_pin(SIGNAL); /* does it come back in? */
        const u32 route = pin < 0 ? 0u : route_of((u32)pin) & ~EBM_GPIO_OEN_SEL;
        if (pin >= 0 && bit_of(enabled, (u32)pin) && route == (u32)SIGNAL && seen((u32)pin)) receive(byte);
        out.rest = out.until + (u64)((*cell(PAUSES_AT) >> 10 & 1023u) * cycles_per_byte() / 10.0);
        out.begin = out.until;
        out.until = out.count ? out.until + (u64)cycles_per_byte() : 0u;
        if (out.count) take_out();
    }
    if (fetched < mails && now >= mail[fetched].at) {
        const u32 input = *cell(ebm_iomux_reg_addr(mail_pin)) & EBM_BIT(9);
        if (uart_on() && input_pin(SIGNAL) == (int)mail_pin && input && !analog(mail_pin)) receive(mail[fetched].byte);
        ++fetched;
    }
}

/* ---- An SPI chip ---- */
#if !defined(LX6)
static struct { u32 select, clock, in, out, mode, bits; int chosen, level; u8 got[1000]; } chip;
static u32 transfers;
static double bit_cycles;

static u8 answer(u32 n) { return (u8)(n * 37u + 11u); }

static void chip_look(void)
{
    if (!chip.clock) return;
    const int chosen = !pad(chip.select), level = pad(chip.clock), cpol = chip.mode >> 1, cpha = chip.mode & 1u;
    int shift = 0;
    if (chosen && !chip.chosen) {
        assert(level == cpol); /* the clock rests where this mode wants it */
        chip.bits = 0u;
        shift = !cpha;
    } else if (chosen && level != chip.level) {
        const int leading = level != cpol;
        if (leading != cpha) {
            assert(chip.bits / 8u < sizeof chip.got);
            u8 *const to = &chip.got[chip.bits / 8u];
            *to = (u8)(*to << 1 | pad(chip.in));
            ++chip.bits;
        } else shift = 1;
    }
    if (!chosen) outside[chip.out] = -1;
    else if (shift) outside[chip.out] = answer(chip.bits / 8u) >> (7u - chip.bits % 8u) & 1;
    chip.chosen = chosen;
    chip.level = level;
}
#else
static void chip_look(void) {}
#endif

/* ---- Time ---- */
static void settle(void);

static u32 shown(u32 bank) /* what the chip tells this core */
{
    u32 all = 0u;
    for (u32 pin = 32u * bank; pin < PINS && pin < 32u * bank + 32u; ++pin)
        if (bit_of(hits, pin) && *cell(EBM_GPIO_BASE + EBM_GPIO_PIN0_OFF + 4u * pin) & FIRST_CORE) all |= 1u << pin % 32u;
    return all;
}

static void look(void)
{
    chip_look();
    for (u32 bank = 0u; bank < 2u; ++bank) for (u32 pin = 32u * bank, left = watched[bank]; left; ++pin, left >>= 1) {
        const u32 type = *cell(EBM_GPIO_BASE + EBM_GPIO_PIN0_OFF + 4u * pin) >> 7 & 7u;
        if (!(left & 1u) || !type) continue;
        assert(type == 4u || type == 5u); /* edges get lost on the classic ESP32 */
        if (seen(pin) == (type == 5u)) hits[bank] |= 1u << pin % 32u;
    }
}

static u32 asserted(void)
{
    u32 all = 0u;
    if (alarmed && *cell(TIMER_ENABLE_AT) & 1u && *cell(TIMER_ROUTE_AT) == TIMER_LINE) all |= EBM_BIT(TIMER_LINE);
    if (*cell(PIN_ROUTE_AT) == PIN_LINE && (shown(0u) | (PINS > 32u ? shown(1u) : 0u))) all |= EBM_BIT(PIN_LINE);
    return all;
}

static void interrupts(void)
{
    for (u32 n = 0u; state == (u32)OPEN && asserted() & lines; ++n) {
        assert(table && n < 1000u);
        state = INSIDE;
        now += 60u;
        ebm_irq_run();
        settle();
        assert(state == INSIDE && !inside); /* nobody has let others in meanwhile */
        state = OPEN;
        look();
    }
}

static void advance(u64 by)
{
    const u64 end = now + by;
    do {
        u64 next = end;
        if (timer_due() < next) next = timer_due();
        if (uart_due() < next) next = uart_due();
        if (next > now) now = next;
        if (now >= timer_due()) {
            from_zero = timer_due();
            alarmed = 1u;
            *cell(TIMER_AT) &= ~ALARM;
        }
        uart_run();
        look();
        interrupts();
    } while (now < end);
}

u32 ebm_irq_off(void)
{
    settle();
    const u32 before = state;
    state = CLOSED;
    return before;
}

void ebm_irq_on(u32 before)
{
    settle();
#if defined(C3)
    before = state | (before & 8u);
#endif
    state = before;
    interrupts();
}

static void take_table(u32 line) { table |= EBM_BIT(line); }

static u32 waiting(void)
{
    u32 all = asserted() & lines;
#if defined(C3)
    all &= 0u - all; /* this CPU names only one */
#endif
    return all;
}

#if !defined(LX6)
static void spi_run(void)
{
    static u32 clock, user, misc, bits;
    const u32 command = *cell(SPI_AT), on = *cell(CLOCK_AT) & EBM_BIT(6) && !(*cell(RESET_AT) & EBM_BIT(6));
    if (!(command & (TAKE | START))) return;
    assert(on && *cell(SPI_AT + 0xe8u) == (CPU_MHZ == 40 ? 3u : 7u));
    *cell(SPI_AT) = 0u;
    if (command & TAKE) clock = *cell(SPI_AT + 0x0cu), user = *cell(SPI_AT + 0x10u), misc = *cell(SPI_AT + 0x20u), bits = *cell(SPI_AT + 0x1cu) + 1u;
    const int rest = misc >> 29 & 1u, late = rest ^ (int)(user >> 9 & 1u);
    assert((misc & 0x3fu) == 0x3fu && (user & ~EBM_BIT(9)) == (EBM_BIT(28) | EBM_BIT(27) | 1u));
    spi_clock = rest;
    if (!(command & START)) return;
    assert(bits && bits <= 512u && !(bits % 8u) && !*cell(SPI_AT + 0x30u)); /* no DMA */
    ++transfers;
    const double by = clock >> 31 ? 1.0 : ((clock >> 18 & 15u) + 1.0) * ((clock >> 12 & 63u) + 1.0);
    assert(clock >> 31 || ((clock & 63u) == (clock >> 12 & 63u) && (clock >> 6 & 63u) < (clock & 63u)));
    bit_cycles = by * CPU_HZ / BUS_HZ;
    for (u32 i = 0u; i < bits; ++i) {
        u32 *const word = cell(SPI_AT + 0x98u + i / 32u * 4u);
        const u32 place = (i / 8u % 4u) * 8u + 7u - i % 8u;
        int got = 1;
        if (!late) spi_data = *word >> place & 1u;
        advance((u64)(bit_cycles / 2.0) + 1u);
        if (!late) got = input_pin(MISO_SIGNAL) < 0 || seen((u32)input_pin(MISO_SIGNAL));
        spi_clock = !rest;
        if (late) spi_data = *word >> place & 1u;
        look();
        advance((u64)(bit_cycles / 2.0) + 1u);
        if (late) got = input_pin(MISO_SIGNAL) < 0 || seen((u32)input_pin(MISO_SIGNAL));
        spi_clock = rest;
        look();
        *word = (*word & ~(1u << place)) | (u32)got << place;
    }
}
#endif

static void settle(void)
{
    const u32 at = last_at;
    if (!at) return;
    u32 *const v = cell(at);
    const u32 value = *v, pins_at = EBM_GPIO_BASE + EBM_GPIO_PIN0_OFF;
    last_at = 0u;
    if (at == UART_AT || value != last_value) again = 0u;
    for (u32 w = 0u; w < 2u; ++w) {
        const u32 up = EBM_GPIO_BASE + (w ? 0x14u : 0x08u), on = EBM_GPIO_BASE + (w ? 0x30u : 0x24u), clear = EBM_GPIO_BASE + (w ? 0x58u : 0x4cu);
        if (at == up) latch[w] |= value, *v = 0u;
        if (at == up + 4u) latch[w] &= ~value, *v = 0u;
        if (at == on) enabled[w] |= value, *v = 0u;
        if (at == on + 4u) enabled[w] &= ~value, *v = 0u;
        if (at == clear) hits[w] &= ~value, *v = 0u;
    }
    if (at >= pins_at && at < pins_at + 4u * PINS) {
        const u32 pin = (at - pins_at) / 4u, bit = 1u << pin % 32u;
        watched[pin / 32u] = value >> 7 & 7u ? watched[pin / 32u] | bit : watched[pin / 32u] & ~bit;
    }
    if (at == TIMER_AT) {
        assert(*cell(CLOCK_AT) & EBM_BIT(13) && !(*cell(RESET_AT) & EBM_BIT(13)));
        if (value & RUN && !(last_value & RUN)) from_zero = now;
        if (value & ALARM && !(last_value & ALARM)) armed = now;
    }
    if (at == TIMER_AT + 0x20u && value) from_zero = now, *v = 0u;
    if (at == TIMER_CLEAR_AT) alarmed &= ~value, *v = 0u;
    if (at == RESET_AT && value & EBM_BIT(5)) { /* the serial port forgets everything but where it was in its memories */
        out.count = in.count = 0u;
        out.taken = out.begin = out.until = out.rest = 0u;
#if !defined(LX6)
        out.from = (out.from + 1u) / 2u * 2u % 128u;
#endif
        *cell(UART_AT + 0x14u) = 0u;
        *cell(UART_AT + 0x78u) = 0u;
        *cell(PAUSES_AT) = 256u << 10 | 256u;
        *cell(UART_AT + 0x20u) = FORMAT;
        *cell(UART_AT + 4u) = 0u;
    }
    if (at == UART_AT) {
        if (value >> 16 == 0x5a5au) { /* it was read */
#if defined(LX6)
            assert(state != (u32)OPEN); /* an interrupt now can stop the whole chip (CPU-3.21) */
            assert(in.count || in.from != in.to || *cell(UART_AT + 4u) & OVERFLOW); /* its count can be behind */
#else
            assert(in.count);
#endif
            in.from = (in.from + 1u) % 128u;
            in.count -= in.count > 0u;
        } else {
            assert(uart_on() && value < 256u && out.count < 128u);
            out.byte[out.to] = (u8)value;
            out.to = (out.to + 1u) % 128u;
            if (++out.count > most) most = out.count;
            if (!out.until) {
                const u64 from = now > out.rest ? now : out.rest;
                out.taken = from + (u64)(3.0 * step());
                out.begin = from + (u64)(8.0 * step());
                out.until = out.begin + (u64)cycles_per_byte();
            }
        }
        *v = 0u;
    }
#if defined(LX6)
    assert(at != UART_AT + 0x1cu || state != (u32)OPEN); /* an interrupt now can make the count too low (UART-3.17) */
#endif
    if (at == UART_AT + 0x10u) *cell(UART_AT + 4u) &= ~value, *v = 0u;
    if (at == UART_AT + 0x20u && value & 3u << 17) {
#if defined(LX6)
        assert(!"this can also hit UART2");
#endif
        if (value & EBM_BIT(17)) memset(&in, 0, sizeof in);
        if (value & EBM_BIT(18)) memset(&out, 0, sizeof out);
    }
#if !defined(LX6)
    if (at == RESET_AT && value & EBM_BIT(6)) for (u32 i = 0u; i < CELLS; ++i) if ((cells[i].at & 0xfffff000u) == SPI_AT) cells[i].value = 0u;
    if (at == SPI_AT) spi_run();
#endif
    look();
}

static u64 next_change(void) /* when a register can show something new */
{
    u64 next = timer_due() < uart_due() ? timer_due() : uart_due();
    if (out.until && now < out.begin && out.begin < next) next = out.begin;
    if (now < out.rest && out.rest < next) next = out.rest;
    return next;
}

static volatile u32 *port(u32 address)
{
    static u32 looked[2];
    settle();
    if (address != looked[0] && address != looked[1]) again = 0u;
    if (address != looked[0]) looked[1] = looked[0], looked[0] = address;
    u64 by = 8u;
    if (++again > 8u) { /* it waits, so go on to where that can end */
        const u64 next = next_change();
        by = next == ~0ull ? 40u : next > now + 8u ? next - now : 8u;
    }
    advance(by);
    u32 *const v = cell(address);
    if (address == EBM_GPIO_BASE + 0x3cu || address == EBM_GPIO_BASE + 0x40u) {
        *v = 0u;
        for (u32 pin = address & 0x40u ? 32u : 0u, i = 0u; i < 32u && pin < PINS; ++i, ++pin) if (ebm_iomux_reg_addr(pin)) *v |= (u32)seen(pin) << i;
    }
#if defined(LX6)
    if (address == EBM_GPIO_BASE + 0x68u) *v = shown(0u);
    if (address == EBM_GPIO_BASE + 0x7cu) *v = shown(1u);
    if (address == TIMER_AT + 0xa0u) *v = alarmed & *cell(TIMER_ENABLE_AT);
    /* Its count is one too low (UART-3.17), and 255 if nothing is there. The places are right. */
    if (address == UART_AT + 0x1cu) *v = (in.count - 1u) % 256u | out.count << 16 | (sender_busy() ? 2u << 24 : 0u);
    if (address == UART_AT + 0x60u) *v = (512u + in.from) << 2 | (512u + in.to) << 13;
#else
    if (address == EBM_GPIO_BASE + 0x5cu) *v = shown(0u);
    if (address == EBM_GPIO_BASE + 0x68u) *v = PINS > 32u ? shown(1u) : 0u;
    if (address == TIMER_AT + 0x78u) *v = alarmed & *cell(TIMER_ENABLE_AT);
    if (address == UART_AT + 0x1cu) *v = in.count | out.count << 16;
    if (address == UART_AT + 0x6cu) *v = sender_busy() ? 2u << 4 : 0u;
#endif
    if (address == UART_AT) *v = 0x5a5a0000u | in.byte[in.from];
    last_at = address;
    last_value = *v;
    return v;
}

u32 cycles(void)
{
    settle();
    advance(8u);
    return (u32)now;
}

void delay_us(u32 us)
{
    settle();
    advance((u64)us * CPU_MHZ);
}

/* ---- Timer ---- */
static struct { u32 calls; u64 at[4000]; } note;

static void write_down(void *what)
{
    assert(what == &note && note.calls < 4000u);
    note.at[note.calls++] = now;
}

static void once(void *what)
{
    write_down(what);
    ebm_timer_irq_stop();
}

static void longer(void *what)
{
    write_down(what);
    assert(ebm_timer_irq_start(100u * (note.calls + 1u), longer, what));
}

static void slow(void *what)
{
    write_down(what);
    if (note.calls < 4u) delay_us(250u);
}

static double us(u64 t) { return (double)t / CPU_MHZ; }
static const double slack = 800.0 / CPU_MHZ; /* in microseconds: the program needs some time itself */

static void test_timer(void)
{
    assert(!ebm_timer_irq_start(0u, write_down, &note) && !ebm_timer_irq_start(9u, write_down, &note) && !ebm_timer_irq_start(100u, NULL, &note));
    ebm_timer_irq_stop(); /* nothing runs yet, so this leaves the timer to others */
    assert(state == CLOSED && !last_at && !*cell(TIMER_AT));

    static const u32 periods[] = { 10u, 11u, 100u, 999u, 1000u, 12345u, 1000000u, 4294967295u };
    for (u32 i = 0u; i < sizeof periods / sizeof *periods; ++i) {
        const u32 p = periods[i], n = p < 1000u ? 300u : 3u;
        note.calls = 0u;
        const u64 begin = now;
        assert(ebm_timer_irq_start(p, write_down, &note) && state == (u32)OPEN);
        for (u32 k = 0u; k < n; ++k) delay_us(p);
        assert(note.calls == n || note.calls == n - 1u);
        assert(us(note.at[0] - begin) >= p && us(note.at[0] - begin) < p + slack);
        assert(fabs(us(note.at[note.calls - 1u] - note.at[0]) - (note.calls - 1.0) * p) < slack); /* exact, no matter how long it runs */
    }
    ebm_timer_irq_stop();
    note.calls = 0u;
    delay_us(1000u);
    assert(!note.calls && state == (u32)OPEN);

    assert(ebm_timer_irq_start(100u, once, &note));
    delay_us(1000u);
    assert(note.calls == 1u);

    note.calls = 0u; /* each call sets the time until the next: 100, 200, 300 and 400 us */
    assert(ebm_timer_irq_start(100u, longer, &note));
    delay_us(1050u);
    ebm_timer_irq_stop();
    assert(note.calls == 4u);
    for (u32 k = 1u; k < 4u; ++k) assert(fabs(us(note.at[k] - note.at[k - 1u]) - 100.0 * (k + 1u)) < slack);

    note.calls = 0u; /* a function that is too slow loses calls, but the timer goes on */
    assert(ebm_timer_irq_start(100u, slow, &note));
    delay_us(2000u);
    assert(note.calls >= 15u && note.calls <= 17u && fabs(us(note.at[note.calls - 1u] - note.at[note.calls - 2u]) - 100.0) < slack);

    for (u32 off = 50u; off <= 1050u; off += 100u) { /* interrupts are off for that long, in microseconds after a call */
        note.calls = 0u;
        assert(ebm_timer_irq_start(100u, write_down, &note));
        while (!note.calls) delay_us(1u);
        const u32 before = ebm_irq_off();
        delay_us(off);
        assert(note.calls == 1u);
        ebm_irq_on(before);
        delay_us(1u);
        assert(note.calls == (off < 100u ? 1u : off < 200u ? 2u : 3u)); /* one was waiting. If the next one is due as well, it comes at once */
        delay_us(320u);
        const double since = us(note.at[note.calls - 1u] - note.at[0]), begin = off < 200u ? 0.0 : off; /* of the periods */
        assert(fabs(remainder(since - begin, 100.0)) < 1.0 + slack && note.calls >= 4u);
    }
    ebm_timer_irq_stop();
}

/* ---- Pins ---- */
static void count(void *what) { ++*(u32 *)what; }

static u32 victim;
static void detach_victim(void *what)
{
    count(what);
    ebm_gpio_irq_detach(victim);
}

static void attach_again(void *what)
{
    count(what);
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_FALLING, count, what));
}

static void set(u32 pin, int level) /* somebody outside moves it */
{
    outside[pin] = level;
    delay_us(5u);
}

static void test_pins(void)
{
    u32 a = 0u, b = 0u;
    for (u32 pin = 0u; pin < 70u; ++pin) {
        const int may = pin < sizeof usable_pins - 1u && usable_pins[pin] == '*';
        if (pin < PINS) as_started(pin);
        assert(ebm_gpio_irq_attach(pin, EBM_IRQ_RISING, count, &a) == may);
        if (!may) continue;
        for (u32 edge = EBM_IRQ_RISING; edge <= EBM_IRQ_ANYEDGE; ++edge) for (u32 start = 0u; start < 2u; ++start) {
            set(pin, (int)start);
            a = 0u;
            assert(ebm_gpio_irq_attach(pin, edge, count, &a));
            delay_us(5u);
            assert(!a); /* nothing has happened yet */
            for (u32 n = 1u; n <= 10u; ++n) set(pin, (int)(start ^ (n & 1u)));
            assert(a == (edge == EBM_IRQ_ANYEDGE ? 10u : 5u));
        }
        ebm_gpio_irq_detach(pin);
        a = 0u;
        set(pin, 1);
        set(pin, 0);
        assert(!a);
        outside[pin] = -1;
    }
    assert(!ebm_gpio_irq_attach(4u, 0u, count, &a) && !ebm_gpio_irq_attach(4u, 4u, count, &a) && !ebm_gpio_irq_attach(4u, EBM_IRQ_RISING, NULL, &a));

    /* A pin that was analog before. And what the pin is otherwise stays: a pull-up, or an output. */
#if defined(LX6)
    static const u32 analog_pins[] = { 25u, 26u, 32u, 33u, 34u, 35u, 36u, 37u, 38u, 39u };
    static const u32 at[] = { 0x3ff4847cu, 0x3ff48480u, 0x3ff48484u, 0x3ff48488u, 0x3ff4848cu };
    for (u32 i = 0u; i < 10u; ++i) {
        for (u32 k = 0u; k < 5u; ++k) *cell(at[k]) = ~0u;
        assert(analog(analog_pins[i]) && ebm_gpio_irq_attach(analog_pins[i], EBM_IRQ_RISING, count, &a) && !analog(analog_pins[i]));
        ebm_gpio_irq_detach(analog_pins[i]);
    }
#elif defined(S3)
    *cell(0x60008484u + 4u * 4u) = EBM_BIT(19);
    assert(analog(4u) && ebm_gpio_irq_attach(4u, EBM_IRQ_RISING, count, &a) && !analog(4u));
#endif
    ebm_gpio_pad_cfg(4u, 0, 1, 2u);
    a = 0u;
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_FALLING, count, &a));
    set(4u, 0);
    set(4u, -1); /* let go, so the pull-up takes it back */
    set(4u, 0);
    assert(a == 2u && *cell(ebm_iomux_reg_addr(4u)) & EBM_BIT(8));
    set(4u, -1);
    ebm_gpio_simple_out(4u, 0);
    a = 0u;
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_ANYEDGE, count, &a));
    for (u32 n = 0u; n < 10u; ++n) ebm_gpio_write(4u, 1), ebm_gpio_write(4u, 0), delay_us(5u); /* pulses that are over before the function runs */
    assert(a == 20u && bit_of(enabled, 4u));
    a = 0u;
    const u32 before = ebm_irq_off();
    ebm_gpio_write(4u, 1);
    delay_us(50u);
    assert(!a);
    ebm_irq_on(before);
    assert(a == 1u);

    /* Two pins that move right after each other, at every distance. */
    ebm_gpio_simple_out(5u, 0);
    ebm_gpio_write(4u, 0);
    delay_us(5u);
    assert(ebm_gpio_irq_attach(5u, EBM_IRQ_ANYEDGE, count, &b) && ebm_gpio_irq_attach(4u, EBM_IRQ_ANYEDGE, count, &a));
    a = b = 0u;
    for (u32 gap = 0u; gap < 400u; ++gap) {
        ebm_gpio_write(4u, !(gap & 1u));
        settle();
        advance(gap);
        ebm_gpio_write(5u, !(gap & 1u));
        delay_us(5u);
    }
    assert(a == 400u && b == 400u);

    /* One function detaches the other pin, although both have changed. And one attaches its own pin again. */
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_ANYEDGE, detach_victim, &a));
    victim = 5u;
    a = b = 0u;
    const u32 off = ebm_irq_off();
    ebm_gpio_write(4u, 1);
    ebm_gpio_write(5u, 1);
    delay_us(1u);
    ebm_irq_on(off);
    ebm_gpio_write(5u, 0);
    delay_us(5u);
    assert(a == 1u && !b);
    ebm_gpio_write(4u, 0);
    delay_us(5u);
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_RISING, attach_again, &a));
    a = 0u;
    for (u32 n = 0u; n < 3u; ++n) ebm_gpio_write(4u, 1), delay_us(5u), ebm_gpio_write(4u, 0), delay_us(5u);
    assert(a == 4u); /* up, and then three times down */

    /* Beside the timer. */
    note.calls = a = 0u;
    assert(ebm_gpio_irq_attach(4u, EBM_IRQ_ANYEDGE, count, &a) && ebm_timer_irq_start(10u, write_down, &note));
    for (u32 n = 0u; n < 1000u; ++n) ebm_gpio_write(4u, !(n & 1u)), delay_us(3u);
    ebm_timer_irq_stop();
    assert(a == 1000u && note.calls > 250u);
    ebm_gpio_irq_detach(4u);
    ebm_gpio_out_enable(4u, 0);
    ebm_gpio_out_enable(5u, 0);
    settle();
}

/* ---- Serial port ---- */
enum { TX = 4, RX = 5, FASTEST = CPU_MHZ == 40 ? 2500000 : 5000000 };

static void post(u32 pin, u32 first, u32 n, double baud) /* from outside, at their own rate */
{
    mail_pin = pin;
    mails = fetched = 0u;
    for (u32 i = 0u; i < n; ++i) mail[i].byte = (u8)(first + i), mail[i].at = now + (u64)((i + 1.0) * 10.0 * CPU_HZ / baud);
    mails = n;
}

static void fetch(void *to) /* from the timer */
{
    u32 *const n = to;
    static u8 some[128];
    const u32 got = ebm_uart_read(some, sizeof some);
    for (u32 i = 0u; i < got; ++i) assert(some[i] == (u8)(*n + i));
    *n += got;
}

static void hold_up(void *what) /* an interrupt that takes a while */
{
    (void)what;
    delay_us(20u);
}

static void test_uart(void)
{
    static u8 data[3000], back[3000];
    for (u32 i = 0u; i < sizeof data; ++i) data[i] = (u8)(i * 7u + i / 256u);
    assert(!ebm_uart_write(data, 5u) && !ebm_uart_avail() && !ebm_uart_read(back, 5u));
    ebm_uart_flush();
    ebm_uart_deinit();

    static struct { u32 at, value; } kept[CELLS];
    memcpy(kept, cells, sizeof kept);
    for (int pin = -2; pin < 70; ++pin) {
        const int may = pin >= 0 && pin < (int)sizeof usable_pins - 1 && usable_pins[pin] == '*', may_send = may && BOTH[pin] == '*';
        if (pin >= 0 && !may_send) assert(!ebm_uart_init(pin, RX, 9600u));
        if (pin >= 0 && !may) assert(!ebm_uart_init(TX, pin, 9600u));
    }
    assert(!ebm_uart_init(-1, -1, 9600u) && !ebm_uart_init(TX, RX, 0u) && !ebm_uart_init(TX, RX, 299u) && !ebm_uart_init(TX, RX, FASTEST + 1u));
    assert(!memcmp(kept, cells, sizeof kept)); /* and nothing has changed */

    for (int pin = 0; pin < (int)PINS; ++pin) {
        if (usable_pins[pin] != '*') continue;
        if (BOTH[pin] == '*') {
            assert(ebm_uart_init(pin, -1, 115200u));
            sents = 0u;
            assert(ebm_uart_write(data, 3u) == 3u);
            ebm_uart_flush();
            assert(sents == 3u && !memcmp(sent, data, 3u) && bit_of(enabled, (u32)pin) && !analog((u32)pin) && !ebm_uart_avail());
        }
#if defined(LX6)
        for (u32 k = 0x3ff4847cu; k <= 0x3ff4848cu; k += 4u) *cell(k) = ~0u;
#endif
        as_started((u32)pin);
        assert(ebm_uart_init(-1, pin, 115200u) && !driven((u32)pin) && pad((u32)pin) == 1);
        post((u32)pin, 65u, 3u, 115200.0);
        delay_us(300u);
        assert(ebm_uart_avail() == 3u && ebm_uart_read(back, 2u) == 2u && back[0] == 65u && back[1] == 66u);
        assert(ebm_uart_read(back, sizeof back) == 1u && back[0] == 67u && !ebm_uart_read(back, sizeof back));
    }

    for (u32 baud = 300u; baud <= FASTEST; baud += baud < 20000u ? 7u : 1999u) { /* never more than 0.2% off, and as it says */
        const u32 real = ebm_uart_init(TX, RX, baud);
        const double got = 10.0 * CPU_HZ / cycles_per_byte();
        assert(fabs(got / baud - 1.0) <= 0.00197 && fabs(got - real) <= 0.51);
    }

    static const u32 rates[] = { 300u, 9600u, 31250u, 115200u, 921600u, FASTEST };
    for (u32 i = 0u; i < sizeof rates / sizeof *rates; ++i) { /* it hears itself, mostly with more than the chip can keep */
        const u32 n = i ? 150u * i : 3u;
        assert(ebm_uart_init(TX, TX, rates[i]));
        sents = most = 0u;
        u32 to = 0u, from = 0u;
        const u64 begin = now;
        while (from < n) {
            if (to < n) to += ebm_uart_write(data + to, n - to < 50u ? n - to : 50u);
            from += ebm_uart_read(back + from, n - from);
        }
        assert(!memcmp(data, back, n) && sents == n && most <= 120u);
        assert(us(now - begin) >= 0.995 * n * 1e7 / rates[i] && us(now - begin) < 1.005 * n * 1e7 / rates[i] + 50.0);
        const u64 then = now;
        for (u32 k = 1u; k <= 2u; ++k) {
            ebm_uart_write(data, 1u);
            ebm_uart_flush();
            assert(sents == n + k && now >= sent_at); /* not before the last bit */
        }
        assert(us(now - then) < 2.01e7 / rates[i] + slack); /* and no pause after it */
    }

    /* Starting again drops what was not fetched or sent, and then every byte is right. */
    for (u32 i = 0u; i < 300u; ++i) {
        static const u32 next_rates[] = { 300u, 9600u, 115200u, FASTEST };
        const u32 unread = i % 7u + (i % 50u ? 0u : 121u), unsent = i % 5u + (i % 30u ? 0u : 110u);
        assert(ebm_uart_init(TX, TX, 115200u) && ebm_uart_write(data, unread) == unread);
        ebm_uart_flush();
        assert(ebm_uart_avail() == (unread > 128u ? 0u : unread) && ebm_uart_write(data, unsent) == unsent);
        advance(i * 97u % 30000u);
        assert(ebm_uart_init(TX, TX, next_rates[i % 4u]) && !ebm_uart_avail() && !ebm_uart_lost());
        sents = 0u;
        assert(ebm_uart_write(data + 200, 3u) == 3u);
        ebm_uart_flush();
        assert(sents == 3u && !memcmp(sent, data + 200, 3u));
        assert(ebm_uart_read(back, sizeof back) == 3u && !memcmp(back, data + 200, 3u) && !ebm_uart_avail());
    }

    /* Waiting for the last byte, from every moment after the write on. Also if interrupts hold it up. */
    for (u32 i = 0u; i < 6u; ++i) for (u32 held = 0u; held < 2u; ++held) {
        static const u32 slow_to_fast[] = { 300u, 1200u, 9600u, 31250u, 115200u, FASTEST };
        assert(ebm_uart_init(TX, TX, slow_to_fast[i]) && (!held || ebm_timer_irq_start(37u, hold_up, NULL)));
        for (u32 later = 0u; later < 300u; ++later) {
            sents = 0u;
            ebm_uart_write(data, 1u);
            settle();
            advance(later * (i < 2u ? 40u : 1u));
            ebm_uart_flush();
            assert(sents == 1u && now >= sent_at && ebm_uart_read(back, 2u) == 1u && back[0] == data[0]);
        }
        if (held) ebm_timer_irq_stop();
    }

    /* The chip keeps 128. If one more comes, all of them are thrown away, and it goes on from there. */
    static const u32 unread[] = { 127u, 128u, 129u, 128u, 200u, 129u, 255u, 256u, 129u, 128u, 257u, 384u, 399u };
    assert(ebm_uart_init(TX, RX, 115200u));
    for (u32 i = 0u, losses = 0u; i < sizeof unread / sizeof *unread; ++i) {
        const u32 there = unread[i] > 128u ? 0u : unread[i];
        post(RX, 0u, unread[i], 115200.0);
        delay_us(87u * unread[i] + 100u);
        losses += unread[i] > 128u;
        assert(ebm_uart_avail() == there && ebm_uart_lost() == losses && ebm_uart_read(back, sizeof back) == there);
        for (u32 k = 0u; k < there; ++k) assert(back[k] == k);
        for (u32 k = 0u; k < 200u; ++k) {
            assert(!ebm_uart_avail() && !ebm_uart_read(back, sizeof back));
            post(RX, 7u * k, 1u, 115200.0);
            delay_us(100u);
            assert(ebm_uart_read(back, sizeof back) == 1u && back[0] == (u8)(7u * k));
        }
        assert(ebm_uart_lost() == losses);
    }

    /* The one too many can also come while the program fetches the others. It gets them right, or none. */
    u32 whole = 0u, none = 0u;
    for (u32 gap = 0u; gap < 1000u; ++gap) {
        assert(ebm_uart_init(TX, RX, 5000000u / (CPU_MHZ == 40 ? 2u : 1u)) && !ebm_uart_lost());
        post(RX, 0u, 128u, 5e6);
        delay_us(300u);
        mail[0].byte = 128u;
        mail[0].at = now + gap;
        mails = 1u;
        fetched = 0u;
        const u32 got = ebm_uart_read(back, sizeof back);
        for (u32 k = 0u; k < got; ++k) assert(back[k] == k);
        assert(got == 0u || got == 128u);
        assert(ebm_uart_lost() == !got);
        whole += got == 128u;
        none += !got;
        delay_us(10u);
        const u32 rest = ebm_uart_read(back, sizeof back);
        assert(rest == (got == 128u) && (!rest || back[0] == 128u)); /* then that one is still there */
    }
    assert(whole && none);

    /* Late in a stream that goes on: after the loss, the chip's count fits at once, and every byte is right again. */
    assert(ebm_uart_init(TX, RX, FASTEST));
    post(RX, 0u, 400u, FASTEST);
    delay_us(200u * 10u * 1000u / (FASTEST / 1000u));
    assert(!ebm_uart_avail() && ebm_uart_lost() == 1u);
    settle();
    assert(in.count == (in.to - in.from) % 128u);
    u32 late = 0u;
    while (fetched < mails || ebm_uart_avail()) late += ebm_uart_read(back + late, 50u);
    assert(ebm_uart_lost() == 1u && late > 150u && late < 272u);
    for (u32 k = 0u; k < late; ++k) assert(back[k] == (u8)(400u - late + k));

    /* An interrupt on the sending pin does not take it away from the port. */
    static const u32 senders[] = { TX, PINS > 33u ? 33u : 10u };
    for (u32 i = 0u; i < 2u; ++i) {
        assert(ebm_uart_init((int)senders[i], RX, 115200u) && ebm_gpio_irq_attach(senders[i], EBM_IRQ_FALLING, fetch, NULL));
        assert(route_of(senders[i]) == ((u32)SIGNAL | EBM_GPIO_OEN_SEL) && driven(senders[i]));
        ebm_gpio_irq_detach(senders[i]);
    }
    for (u32 pin = 38u; pin < 41u && pin < PINS; ++pin) { /* but from the chip's start-up it does */
        as_started(pin);
        assert(ebm_gpio_irq_attach(pin, EBM_IRQ_FALLING, fetch, NULL) && !driven(pin) && !bit_of(enabled, pin));
        ebm_gpio_irq_detach(pin);
    }
    assert(ebm_uart_init(TX, RX, 115200u) && !ebm_uart_lost());

    /* A timer fetches them while the program sleeps, and while it sends. */
    u32 n = 3u;
    assert(ebm_timer_irq_start(1000u, fetch, &n));
    post(RX, 3u, 400u, 115200.0);
    sents = 0u;
    assert(ebm_uart_write(data, 500u) == 500u);
    ebm_uart_flush();
    delay_us(1000u);
    ebm_timer_irq_stop();
    assert(n == 403u && !ebm_uart_lost() && sents == 500u && !memcmp(sent, data, 500u));

    ebm_uart_deinit();
    assert(!ebm_uart_write(data, 1u));
    settle();
    assert(!bit_of(enabled, TX) && pad(TX) == 1); /* the line stays high */
}

/* ---- SPI ---- */
#if !defined(LX6)
static void test_spi(void)
{
    static u8 data[700], back[701];
    static struct { u32 at, value; } kept[CELLS];
    enum { CS = 6, SCK = 7, DO = 5, DI = 4 };
    for (u32 i = 0u; i < sizeof data; ++i) data[i] = (u8)(i * 29u + i / 256u);
    assert(!ebm_spi_xfer(data, back, 3u));
    ebm_spi_deinit();

    /* All dividers: the smallest product that is not below. */
    for (u32 by = 2u; by <= 1024u; ++by) {
        u32 setting = 0u, best = ~0u;
        for (u32 a = 1u; a <= 16u; ++a) for (u32 b = 2u; b <= 64u; ++b) if (a * b >= by && a * b < best) best = a * b;
        assert(divide(by, &setting) == best && ((setting >> 18 & 15u) + 1u) * ((setting >> 12 & 63u) + 1u) == best && !(setting >> 22));
    }

    memcpy(kept, cells, sizeof kept);
    const u32 mhz = 1000000u;
    for (int pin = -2; pin < 70; ++pin) {
        const int may = pin >= 0 && pin < (int)sizeof usable_pins - 1 && usable_pins[pin] == '*';
        if (!may) assert(!ebm_spi_init(pin, DO, DI, CS, mhz, 0u));
        if (may || pin < 0) continue;
        assert(!ebm_spi_init(SCK, pin, DI, CS, mhz, 0u) && !ebm_spi_init(SCK, DO, pin, CS, mhz, 0u) && !ebm_spi_init(SCK, DO, DI, pin, mhz, 0u));
    }
    assert(!ebm_spi_init(SCK, SCK, DI, CS, mhz, 0u) && !ebm_spi_init(SCK, DO, SCK, CS, mhz, 0u) && !ebm_spi_init(SCK, DO, DI, SCK, mhz, 0u));
    assert(!ebm_spi_init(SCK, DO, DI, DO, mhz, 0u) && !ebm_spi_init(SCK, DO, DI, DI, mhz, 0u) && !ebm_spi_init(SCK, -1, -1, CS, mhz, 0u));
    assert(!ebm_spi_init(SCK, DO, DI, CS, CPU_MHZ == 40 ? 39062u : 78124u, 0u) && !ebm_spi_init(SCK, DO, DI, CS, 0u, 0u));
    assert(!ebm_spi_init(SCK, DO, DI, CS, mhz, 4u) && !memcmp(kept, cells, sizeof kept));

    static const struct { u32 want, by; } rates[] = { { 78126u, 1024u }, { 400000u, 200u }, { 1000000u, 80u }, { 7777777u, 11u }, { 20000000u, 4u },
        { 30000000u, 3u }, { 79999999u, 2u }, { 80000000u, 1u }, { 4000000000u, 1u } }; /* for 80 MHz */
    static const u32 lengths[] = { 1u, 2u, 3u, 4u, 5u, 63u, 64u, 65u, 128u, 700u };
    for (u32 i = 0u; i < sizeof rates / sizeof *rates; ++i) for (u32 mode = 0u; mode < 4u; ++mode) {
        const u32 real = ebm_spi_init(SCK, DO, DI, CS, CPU_MHZ == 40 ? rates[i].want / 2u : rates[i].want, mode);
        assert(real == (u32)BUS_HZ / rates[i].by);
        settle();
        assert(pad(SCK) == (int)(mode >> 1) && pad(CS) == 1);
        memset(&chip, 0, sizeof chip);
        chip.select = CS, chip.clock = SCK, chip.in = DO, chip.out = DI, chip.mode = mode, chip.level = pad(SCK);
        for (u32 k = 0u; k < sizeof lengths / sizeof *lengths; ++k) for (u32 how = 0u; how < 4u; ++how) { /* both, only out, only in, and in place */
            const u32 n = lengths[k];
            memset(back, 0xee, sizeof back);
            if (how == 3u) memcpy(back, data, n);
            transfers = 0u;
            assert(ebm_spi_xfer(how == 2u ? NULL : how == 3u ? back : data, how == 1u ? NULL : back, n) == 1);
            settle();
            assert(chip.bits == 8u * n && pad(CS) == 1 && pad(SCK) == (int)(mode >> 1) && transfers == (n + 63u) / 64u); /* chosen only once */
            for (u32 b = 0u; b < n; ++b) assert(chip.got[b] == (how == 2u ? 0xffu : data[b]) && back[b] == (how == 1u ? 0xeeu : answer(b)));
            assert(how == 3u || back[n] == 0xeeu);
        }
        assert(fabs(CPU_HZ / bit_cycles - real) < 1.0);
        chip.clock = 0u;
    }
    assert(ebm_spi_xfer(data, back, 0u) == 1 && (CPU_MHZ == 40 || ebm_spi_init(SCK, DO, DI, CS, 78125u, 0u) == 78125u));

    /* Every pin can listen, also those that the chip drives at first. */
    for (u32 pin = 0u; pin < PINS; ++pin) {
        if (usable_pins[pin] != '*' || pin == SCK || pin == DO || pin == CS) continue;
        as_started(pin);
        assert(ebm_spi_init(SCK, DO, (int)pin, CS, 10000000u, 0u) && !driven(pin));
        outside[pin] = 0;
        assert(ebm_spi_xfer(data, back, 2u) && !back[0] && !back[1]);
        outside[pin] = -1;
        assert(ebm_spi_xfer(data, back, 2u) && back[0] == 0xffu && back[1] == 0xffu);
    }

    /* It hears itself on one pin, and nobody on none. */
    assert(ebm_spi_init(SCK, DO, DO, -1, 10000000u, 0u) && ebm_spi_xfer(data, back, sizeof data) && !memcmp(data, back, sizeof data));
    assert(ebm_spi_xfer(NULL, back, 2u) && back[0] == 0xffu && back[1] == 0xffu);
    assert(ebm_spi_init(SCK, DO, -1, CS, 10000000u, 0u) && ebm_spi_xfer(data, back, 3u) && back[0] == 0xffu && back[1] == 0xffu && back[2] == 0xffu);
    assert(ebm_spi_init(SCK, -1, DI, CS, 10000000u, 0u) && ebm_spi_xfer(data, back, 1u) && back[0] == 0xffu); /* the pull-up */

    ebm_spi_deinit();
    assert(!ebm_spi_xfer(data, back, 1u));
    settle();
    for (u32 pin = DI; pin <= SCK; ++pin) assert(!bit_of(enabled, pin));
    assert(pad(CS) == 1);
}
#endif

/* ---- ebm_probe.h ---- */
static char said[2000];
static u32 saids, line_length, longest_line;
static int free_port;

int can_print(void) { return free_port; }
void put(u8 c)
{
    assert(free_port && saids < sizeof said - 1u);
    said[saids++] = (char)c;
    said[saids] = 0;
    if (++line_length > longest_line) longest_line = line_length;
}
void text(const char *s) { while (*s) put((u8)*s++); }
void number(u32 x)
{
    char s[12];
    (void)snprintf(s, sizeof s, "%u", x);
    text(s);
}
void newline(void)
{
    put('\n');
    line_length = 0u;
}

static const char *emit(void)
{
    saids = 0u;
    said[0] = 0;
    EBM_PROBE_EMIT();
    return said;
}

static void measure(u32 slot, u64 length) /* 16 cycles more, for the two looks at the clock */
{
    EBM_PROBE_BEGIN(slot);
    advance(length - 8u);
    EBM_PROBE_END(slot);
}

static void test_probe(void)
{
    switched_off();
    assert(!computed);

    free_port = 1;
    EBM_PROBE_INIT();
    assert(!*emit()); /* nothing to say */
    measure(0u, 100u);
    measure(0u, 50u);
    measure(0u, 151u);
    EBM_PROBE_COUNT(0, 3);
    EBM_PROBE_COUNT(0, 4);
    EBM_PROBE_GAUGE(1, -5);
    EBM_PROBE_GAUGE(7, 0);
    assert(!strcmp(emit(), "PROBE s0=3,50,151,100 g0=7 g1=-5 g7=0\n"));
    free_port = 0;
    const u64 begin = now;
    for (u32 n = 0u; n < 12u; ++n) assert(!*emit()); /* it does not wait. It counts the lines and keeps the values */
    assert(now == begin);
    free_port = 1;
    assert(!strcmp(emit(), "PROBE s0=3,50,151,100 g0=7 g1=-5 g7=0 d=12\n") && !strcmp(emit(), "PROBE s0=3,50,151,100 g0=7 g1=-5 g7=0 d=12\n"));

    EBM_PROBE_INIT(); /* the largest numbers: one line each, and the next report begins on a new one */
    for (u32 slot = 0u; slot < 9u; ++slot) { /* there is no slot 8 */
        measure(slot, 4294967295u);
        measure(slot, 4294967295u);
        EBM_PROBE_GAUGE(slot, -2147483647 - 1);
    }
    ebm_probe.dropped = ~0u;
    for (u32 round = 0u; round < 2u; ++round) {
        char want[80], all[400] = "";
        for (u32 slot = 0u; slot < 8u; ++slot) {
            (void)snprintf(want, sizeof want, "PROBE s%u=2,4294967295,4294967295,4294967295", slot);
            const char *const got = emit();
            assert(!strncmp(got, want, strlen(want)));
            strcat(all, strlen(got) > strlen(want) ? got + strlen(want) : "");
        }
        for (u32 k = 0u; k < 3u; ++k) strcat(all, strstr(all, " d") ? "" : emit());
        assert(strstr(all, " d=4294967295\n"));
        for (u32 slot = 0u; slot < 8u; ++slot) {
            (void)snprintf(want, sizeof want, " g%u=-2147483648", slot);
            assert(strstr(all, want));
        }
    }
    assert(longest_line <= 59u); /* as can_print() promises */

    EBM_PROBE_INIT(); /* a mean of sums beyond 32 bits, rounded down */
    for (u32 n = 0u; n < 1000u; ++n) measure(3u, 4000000000ull + n % 2u);
    assert(!strcmp(emit(), "PROBE s3=1000,4000000000,4000000001,4000000000\n"));
}

int main(void)
{
    for (u32 pin = 0u; pin < PINS; ++pin) outside[pin] = -1, as_started(pin);
    test_timer();
    test_pins();
    test_uart();
#if !defined(LX6)
    test_spi();
#endif
    test_probe();
    puts("PASS spi_uart_irq");
    return 0;
}
