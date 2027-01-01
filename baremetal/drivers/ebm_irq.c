/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_irq.h"
#include "gpio_hal.h"

#if defined(LX6)
#define CLOCK_GATE   EBM_REG(0x3ff000c0u)
#define RESET        EBM_REG(0x3ff000c4u)
#define TIMER(x)     EBM_REG(0x3ff5f000u + (x))
#define TIMER_ENABLE TIMER(0x98u)
#define TIMER_HIT    TIMER(0xa0u)
#define TIMER_CLEAR  TIMER(0xa4u)
#define TIMER_ROUTE  EBM_REG(0x3ff0013cu)
#define PIN_ROUTE    EBM_REG(0x3ff0015cu)
#define PIN_HITS(b)  EBM_REG(EBM_GPIO_BASE + ((b) ? 0x7cu : 0x68u))
#define PIN_ENABLE   EBM_BIT(15) /* for the first core */
#define HOLDS        EBM_BIT(11) /* the timer's interrupt stays on until it is cleared */
#else
#define TIMER(x)     EBM_REG(0x6001f000u + (x))
#define TIMER_ENABLE TIMER(0x70u)
#define TIMER_HIT    TIMER(0x78u)
#define TIMER_CLEAR  TIMER(0x7cu)
#define PIN_ROUTE    EBM_REG(0x600c2040u)
#define PIN_HITS(b)  EBM_REG(EBM_GPIO_BASE + ((b) ? 0x68u : 0x5cu))
#define PIN_ENABLE   EBM_BIT(13)
#define HOLDS        0u
#if defined(S3)
#define CLOCK_GATE   EBM_REG(0x600c0018u)
#define RESET        EBM_REG(0x600c0020u)
#define TIMER_ROUTE  EBM_REG(0x600c20c8u)
#else
#define CLOCK_GATE   EBM_REG(0x600c0010u)
#define RESET        EBM_REG(0x600c0018u)
#define TIMER_ROUTE  EBM_REG(0x600c2080u)
#endif
#endif
#define PIN(p)       EBM_REG(EBM_GPIO_BASE + EBM_GPIO_PIN0_OFF + 4u * (p))
#define PIN_CLEAR(p) EBM_REG(EBM_GPIO_BASE + ((p) < 32u ? 0x4cu : 0x58u))

/* Steps of 1 us, upwards, and from 0 again at the alarm. From a divider of 7 on that is exact, so the alarm needs no correction. */
#define STEPS (EBM_BIT(30) | EBM_BIT(29) | (CPU_MHZ == 40 ? 40u : 80u) << 13 | HOLDS)
#define ALARM EBM_BIT(10)
#define RUN   EBM_BIT(31)

/* Two interrupts of the CPU that nobody else uses. On Xtensa both have level 2. */
#if defined(C3)
enum { TIMER_LINE = 1, PIN_LINE = 2, OPEN = 8 };
#else
enum { TIMER_LINE = 19, PIN_LINE = 20, OPEN = 0 }; /* OPEN: what ebm_irq_on() gets so that interrupts can come */
#endif

static struct { ebm_isr_fn_t fn; void *ctx; } timer;
static struct { ebm_isr_fn_t fn; void *ctx; u32 edges; } pins[EBM_GPIO_MAX + 1u];
static u32 lines;  /* a bit for each of the two that is in use. The ROM leaves others switched on */
static u32 inside; /* one of the functions is running */

/* ---- The CPU. tests/test_spi_uart_irq.c has one of its own. ---- */

#if defined(__riscv)
/* Interrupt n goes to entry n. Anything else stops the program, as in core/vectors.S. */
__asm__ (
    ".pushsection .text.ebm_irq_table, \"ax\"\n"
    ".option push\n.option norvc\n.option norelax\n"
    ".balign 256\n"
    "ebm_irq_table:\n"
    "j ebm_irq_table\n"
    "j ebm_irq_run\n"
    "j ebm_irq_run\n"
    ".rept 29\nj ebm_irq_table\n.endr\n"
    ".option pop\n"
    ".popsection\n");
extern const u8 ebm_irq_table[];

static void take_table(u32 line)
{
    __asm__ volatile ("csrw mtvec, %0" :: "r"((u32)(uptr)ebm_irq_table | 1u) : "memory");
    EBM_REG(0x600c2108u) &= ~EBM_BIT(line);   /* stays on until it is cleared */
    EBM_REG(0x600c2114u + 4u * line) = 2u;    /* priority */
    EBM_REG(0x600c2194u) = 1u;                /* and the lowest one that gets through */
    EBM_REG(0x600c2104u) = lines;
}

static u32 waiting(void)
{
    u32 cause;
    __asm__ volatile ("csrr %0, mcause" : "=r"(cause));
    return EBM_BIT(cause & 31u);
}
#elif defined(__XTENSA__)
/* Level 2 goes to entry 6. Anything else stops the program, as in core/vectors.S.
 *
 * The interrupted code still needs every register that a C function may change. GCC also uses the three of the hardware loop, the sum of the
 * multiplier and SCOMPARE1. The count of the loop has to be 0 meanwhile, or the function could jump back into the interrupted one. And PS
 * has to leave the state of an exception, because hardware loops do not repeat in it. */
__asm__ (
    ".pushsection .text.ebm_irq_table, \"ax\"\n"
    ".balign 1024\n"
    ".begin no-transform\n"
    "ebm_irq_table:\n"
    ".rept 6\nj ebm_irq_table\n.space 61\n.endr\n"
    "j ebm_irq_entry\n.space 61\n"
    ".rept 9\nj ebm_irq_table\n.space 61\n.endr\n"
    "ebm_irq_entry:\n"
    "addi a1, a1, -80\n"
    "s32i a0, a1, 0\ns32i a2, a1, 4\ns32i a3, a1, 8\ns32i a4, a1, 12\ns32i a5, a1, 16\ns32i a6, a1, 20\n"
    "s32i a7, a1, 24\ns32i a8, a1, 28\ns32i a9, a1, 32\ns32i a10, a1, 36\ns32i a11, a1, 40\n"
    "movi a5, 0\n"
    "rsr a2, sar\nrsr a3, lbeg\nrsr a4, lend\nxsr a5, lcount\nrsr a6, acclo\nrsr a7, acchi\nrsr a8, scompare1\n"
    "s32i a2, a1, 44\ns32i a3, a1, 48\ns32i a4, a1, 52\ns32i a5, a1, 56\ns32i a6, a1, 60\ns32i a7, a1, 64\ns32i a8, a1, 68\n"
    "movi a2, 2\n" /* this level still has to wait */
    "wsr a2, ps\n"
    "rsync\n"
    "call0 ebm_irq_run\n"
    "l32i a2, a1, 44\nl32i a3, a1, 48\nl32i a4, a1, 52\nl32i a5, a1, 56\nl32i a6, a1, 60\nl32i a7, a1, 64\nl32i a8, a1, 68\n"
    "wsr a2, sar\nwsr a3, lbeg\nwsr a4, lend\nwsr a5, lcount\nwsr a6, acclo\nwsr a7, acchi\nwsr a8, scompare1\n"
    "isync\n"
    "l32i a11, a1, 40\nl32i a10, a1, 36\nl32i a9, a1, 32\nl32i a8, a1, 28\nl32i a7, a1, 24\n"
    "l32i a6, a1, 20\nl32i a5, a1, 16\nl32i a4, a1, 12\nl32i a3, a1, 8\nl32i a2, a1, 4\nl32i a0, a1, 0\n"
    "addi a1, a1, 80\n"
    "rfi 2\n"
    ".end no-transform\n"
    ".popsection\n");
extern const u8 ebm_irq_table[];

static void take_table(u32 line)
{
    (void)line;
    __asm__ volatile ("wsr.vecbase %0\n\twsr.intenable %1\n\trsync" :: "a"(ebm_irq_table), "a"(lines) : "memory");
}

static u32 waiting(void)
{
    u32 all;
    __asm__ volatile ("rsr.interrupt %0" : "=a"(all));
    return all & lines;
}
#endif

/* ---- Both kinds ---- */

/* The pin waits for a level: high if it is low, and the other way round. Waiting for edges would be simpler, but the classic ESP32 misses some
 * as soon as two pins do that (GPIO-3.14 in Espressif's list of its errors). First the other level, then clear: if the pin has already changed
 * back, that is the next interrupt. */
static void changed(u32 pin)
{
    if (!pins[pin].edges) return; /* detached by the function of another pin, a moment ago */
    const u32 was = PIN(pin);
    PIN(pin) = was ^ EBM_BIT(7);
    PIN_CLEAR(pin) = EBM_BIT(pin % 32u);
    if (pins[pin].edges & (was & EBM_BIT(7) ? EBM_IRQ_RISING : EBM_IRQ_FALLING)) pins[pin].fn(pins[pin].ctx);
}

#if defined(__riscv)
__attribute__((interrupt("machine"))) /* saves the registers */
#endif
void ebm_irq_run(void)
{
    const u32 now = waiting();
    inside = 1u;
    if (now & EBM_BIT(TIMER_LINE) && TIMER_HIT & 1u) {
        TIMER_CLEAR = 1u;
        TIMER(0u) = STEPS | RUN | ALARM; /* the alarm switches itself off each time */
        timer.fn(timer.ctx);
    }
    for (u32 bank = 0u; now & EBM_BIT(PIN_LINE) && bank <= EBM_GPIO_MAX / 32u; ++bank) {
        u32 hits = PIN_HITS(bank);
        for (u32 pin = 32u * bank; hits; ++pin, hits >>= 1) if (hits & 1u) changed(pin);
    }
    inside = 0u;
}

/* Interrupts can come from now on. Inside one of the functions, they still have to wait until it returns. */
static void let_in(u32 line, u32 before)
{
    lines |= EBM_BIT(line);
    take_table(line);
    ebm_irq_on(inside ? before : (u32)OPEN);
}

int ebm_timer_irq_start(u32 period_us, ebm_isr_fn_t fn, void *ctx)
{
    if (period_us < EBM_TIMER_IRQ_MIN_US || !fn) return 0;
    const u32 before = ebm_irq_off();
    CLOCK_GATE |= EBM_BIT(13);
    RESET &= ~EBM_BIT(13); /* only out of reset: a new one would start the watchdog of this group */
#if defined(C3)
    TIMER(0xfcu) |= EBM_BIT(30);
#endif
    TIMER(0u) = STEPS;
    TIMER(0x18u) = 0u;
    TIMER(0x1cu) = 0u;
    TIMER(0x20u) = 1u; /* at 0 now */
    TIMER(0x10u) = period_us;
    TIMER(0x14u) = 0u;
    TIMER_CLEAR = 1u;
    TIMER_ENABLE |= 1u;
    TIMER_ROUTE = TIMER_LINE;
    timer.fn = fn;
    timer.ctx = ctx;
    TIMER(0u) = STEPS | RUN | ALARM;
    let_in(TIMER_LINE, before);
    return 1;
}

void ebm_timer_irq_stop(void)
{
    if (!timer.fn) return; /* then it may belong to somebody else */
    const u32 before = ebm_irq_off();
    TIMER(0u) = STEPS;
    TIMER_ENABLE &= ~1u;
    TIMER_CLEAR = 1u;
    timer.fn = NULL;
    ebm_irq_on(before);
}

/* All pins but those of the flash, USB and the serial port of the PC. */
static int usable(u32 pin)
{
#if defined(S3)
    static const u32 those[2] = { 0x0027ffffu, 0x0001fffeu }; /* 0 to 18, 21, 33 to 48 */
#elif defined(C3)
    static const u32 those[1] = { 0x003007ffu };              /* 0 to 10, 20, 21 */
#else
    static const u32 those[2] = { 0x0eeff035u, 0x000000ffu }; /* 0, 2, 4, 5, 12 to 19, 21 to 23, 25 to 27, 32 to 39 */
#endif
    return pin <= EBM_GPIO_MAX && those[pin / 32u] >> pin % 32u & 1u;
}

/* An analog pin belongs to another part of the chip. On the S3, a USB reset does not change that. */
static void take_back(u32 pin)
{
#if defined(S3)
    /* The chip starts programs in RAM with GPIO38 to 40 as outputs for an external USB chip, whose signals are 55 to 59. An output of the program
     * stays one. */
    if (EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) - 55u < 5u) {
        ebm_gpio_out_enable(pin, 0);
        ebm_gpio_route_out(pin, EBM_GPIO_SIMPLE, 1);
    }
    EBM_REG(0x60008904u) |= EBM_BIT(31); /* the clock of these registers */
    if (pin <= 21u) EBM_REG(0x60008484u + 4u * pin) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28));
#elif defined(LX6)
    if (pin == 25u || pin == 26u) EBM_REG(0x3ff48484u + 4u * (pin - 25u)) &= ~EBM_BIT(10);
    if (pin == 32u || pin == 33u) EBM_REG(0x3ff4848cu) &= ~EBM_BIT(pin - 15u);
    if (pin >= 34u) EBM_REG(pin < 36u ? 0x3ff48480u : 0x3ff4847cu) &= ~EBM_BIT(63u - pin);
#else
    (void)pin;
#endif
}

int ebm_gpio_irq_attach(u32 pin, u32 edge, ebm_isr_fn_t fn, void *ctx)
{
    if (!usable(pin) || edge - 1u > 2u || !fn) return 0;
    ebm_gpio_irq_detach(pin);
    take_back(pin);
    EBM_REG(ebm_iomux_reg_addr(pin)) |= EBM_BIT(9);
    delay_us(1u); /* until the input shows the level */
    const u32 before = ebm_irq_off();
    pins[pin].fn = fn;
    pins[pin].ctx = ctx;
    pins[pin].edges = edge;
    PIN(pin) |= PIN_ENABLE | (ebm_gpio_read(pin) ? 4u : 5u) << 7;
    PIN_CLEAR(pin) = EBM_BIT(pin % 32u);
    PIN_ROUTE = PIN_LINE;
    let_in(PIN_LINE, before);
    return 1;
}

void ebm_gpio_irq_detach(u32 pin)
{
    if (!usable(pin)) return;
    const u32 before = ebm_irq_off();
    PIN(pin) &= ~(31u << 13 | 7u << 7);
    pins[pin].edges = 0u;
    ebm_irq_on(before);
}
