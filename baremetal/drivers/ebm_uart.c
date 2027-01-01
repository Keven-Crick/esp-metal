/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The names of errors of the classic ESP32 are those in Espressif's list. What they do is from there as well. */
#include "ebm_irq.h"
#include "ebm_uart.h"
#include "gpio_hal.h"

#if defined(LX6)
#define UART(x)    EBM_REG(0x3ff50000u + (x))
#define CLOCK_GATE EBM_REG(0x3ff000c0u)
#define RESET      EBM_REG(0x3ff000c4u)
#define SENDING    (counts() & 0x0fff0000u) /* bytes that wait, and the state of the sender */
#define PAUSES     UART(0x40u)
enum { SIGNAL = 17 };
#else
#define UART(x)    EBM_REG(0x60010000u + (x))
#define SENDING    (counts() & 0x03ff0000u || UART(0x6cu) & 0xf0u)
#define PAUSES     UART(0x48u)
#if defined(S3)
#define CLOCK_GATE EBM_REG(0x600c0018u)
#define RESET      EBM_REG(0x600c0020u)
enum { SIGNAL = 15 };
#else
#define CLOCK_GATE EBM_REG(0x600c0010u)
#define RESET      EBM_REG(0x600c0018u)
enum { SIGNAL = 9 };
#endif
#endif
#define WAITING   (counts() >> 16 & 255u)    /* bytes to send */
#define OVERFLOW  EBM_BIT(4)                 /* more than 128 bytes came in, and nobody had fetched them */
#define ROOM      120u                       /* of 128, because a byte may show late in that count */
#define SOURCE_HZ (CPU_MHZ == 40 ? 40000000u : 80000000u)

static int ready, tx;
static u32 lost, moment; /* moment: 16 steps of the port's own clock, in microseconds */

/* The bytes in the two memories of the port: 128 to send, and 128 that came in. */
static u32 counts(void)
{
#if defined(LX6)
    /* If an interrupt hits this read, the count of the received bytes can get one too low (UART-3.17). Then an overflow would show too late. */
    const u32 before = ebm_irq_off(), both = UART(0x1cu);
    ebm_irq_on(before);
    return both;
#else
    return UART(0x1cu);
#endif
}

#if defined(LX6)
/* How many bytes have come in, by the places where the chip writes and reads next. All 128 look like none. */
static u32 ahead(void)
{
    const u32 places = UART(0x60u);
    return ((places >> 13) - (places >> 2)) & 127u;
}
#endif

/* All pins but those of the flash, USB and the serial port of the PC. */
static int usable(int pin, int output)
{
#if defined(S3)
    static const u32 those[2] = { 0x0027ffffu, 0x0001fffeu }; /* 0 to 18, 21, 33 to 48 */
#elif defined(C3)
    static const u32 those[1] = { 0x003007ffu };              /* 0 to 10, 20, 21 */
#else
    static const u32 those[2] = { 0x0eeff035u, 0x000000ffu }; /* 0, 2, 4, 5, 12 to 19, 21 to 23, 25 to 27, 32 to 39 */
    if (output && pin > 33) return 0;
#endif
    (void)output;
    return (u32)pin <= EBM_GPIO_MAX && those[(u32)pin / 32u] >> (u32)pin % 32u & 1u;
}

/* A digital input with a pull-up. */
static void take(u32 pin)
{
    /* an analog pin belongs to another part of the chip. On the S3, a USB reset does not change that */
#if defined(S3)
    EBM_REG(0x60008904u) |= EBM_BIT(31);
    if (pin <= 21u) EBM_REG(0x60008484u + 4u * pin) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28));
#elif defined(LX6)
    if (pin == 25u || pin == 26u) EBM_REG(0x3ff48484u + 4u * (pin - 25u)) &= ~(EBM_BIT(10) | EBM_BIT(17) | EBM_BIT(18));
    if (pin == 32u || pin == 33u) EBM_REG(0x3ff4848cu) &= ~EBM_BIT(pin - 15u);
    if (pin >= 34u) EBM_REG(pin < 36u ? 0x3ff48480u : 0x3ff4847cu) &= ~EBM_BIT(63u - pin);
#endif
    ebm_gpio_out_enable(pin, 0);
    ebm_gpio_route_out(pin, EBM_GPIO_SIMPLE, 1); /* or that does not count: the S3 starts programs in RAM with GPIO38 to 40 as outputs for USB */
    ebm_gpio_pad_cfg(pin, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin, 0);
}

static u8 next(void)
{
#if defined(LX6)
    /* An interrupt during this read can stop the whole chip (CPU-3.21). And it needs a pause before the next one, or that can give the same byte
     * again (CPU-3.16). */
    const u32 before = ebm_irq_off();
    const u8 byte = (u8)UART(0u);
    __asm__ volatile ("nop; nop; nop; nop; nop; nop");
    ebm_irq_on(before);
    return byte;
#else
    return (u8)UART(0u);
#endif
}

/* Forgets what has come in and nobody has fetched. */
static void forget(void)
{
#if defined(LX6)
    /* A reset of this memory can also hit UART2, as the manual says. So read up to the place of the next byte, and after an overflow once around
     * more. At 0 the count stays at 0, so it fits again as soon as the two places are the same, even if bytes keep coming in. */
    for (u32 n = (UART(0x04u) & OVERFLOW ? 128u : 0u) + ahead(); n > 0u; n = ahead()) for (; n > 0u; --n) (void)next();
#else
    UART(0x20u) |= EBM_BIT(17);
    UART(0x20u) &= ~EBM_BIT(17);
#endif
    UART(0x10u) = OVERFLOW;
}

u32 ebm_uart_init(int tx_pin, int rx_pin, u32 baud)
{
    if ((tx_pin >= 0 && !usable(tx_pin, 1)) || (rx_pin >= 0 && !usable(rx_pin, 0)) || (tx_pin < 0 && rx_pin < 0)) return 0u;
    if (baud < 300u || baud > SOURCE_HZ / 16u) return 0u;
    /* The divider counts sixteenths of the clock. It has 12 + 4 bits on the S3 and C3, so at slow rates a whole number divides the clock first. */
#if defined(LX6)
    const u32 first = 1u;
#else
    const u32 first = SOURCE_HZ / baud / 4095u + 1u;
#endif
    const u32 by = (16u * SOURCE_HZ + baud * first / 2u) / (baud * first);

    /* Both lines are high before the port starts, or it would receive or send a wrong byte. */
    ebm_uart_deinit();
    if (tx_pin >= 0) {
        take((u32)tx_pin);
        ebm_gpio_write((u32)tx_pin, 1);
        ebm_gpio_out_enable((u32)tx_pin, 1);
    }
    if (rx_pin < 0) ebm_gpio_route_in_const(SIGNAL, 1);
    else {
        if (rx_pin != tx_pin) take((u32)rx_pin);
        ebm_gpio_route_in(SIGNAL, (u32)rx_pin);
    }
    delay_us(20u);

    CLOCK_GATE |= EBM_BIT(24) | EBM_BIT(5);
    RESET &= ~(EBM_BIT(24) | EBM_BIT(5));
#if !defined(LX6)
    UART(0x78u) |= EBM_BIT(23); /* in this order, or the S3 and C3 send a wrong byte, as ESP-IDF says */
#endif
    RESET |= EBM_BIT(5); /* after this, 8 data bits, no parity and 1 stop bit are set */
    RESET &= ~EBM_BIT(5);
#if !defined(LX6)
    UART(0x78u) = EBM_BIT(25) | EBM_BIT(24) | EBM_BIT(22) | 1u << 20 | (first - 1u) << 12;
#endif
    UART(0x14u) = (by & 15u) << 20 | by >> 4;
    PAUSES &= ~(1023u << 10); /* or the line would rest for 256 bits after the last byte, and ebm_uart_flush() wait for that */
    /* The reset above sets the counts of both memories to 0, but not the places where the port goes on. Without this, old bytes would come first. */
    forget();
#if !defined(LX6)
    UART(0x20u) |= EBM_BIT(18);
    UART(0x20u) &= ~EBM_BIT(18);
#endif
    moment = 16u * first / (SOURCE_HZ / 1000000u) + 1u;
    delay_us(moment);
    if (tx_pin >= 0) ebm_gpio_route_out((u32)tx_pin, SIGNAL, 1);
    tx = tx_pin;
    lost = 0u;
    ready = 1;
    return (16u * SOURCE_HZ / first + by / 2u) / by;
}

u32 ebm_uart_write(const u8 *buf, u32 len)
{
    if (!ready) return 0u;
    for (u32 i = 0u; i < len; ++i) {
        while (WAITING >= ROOM) {}
        UART(0u) = buf[i];
    }
    return len;
}

/* On its way from the memory to the sender, a byte shows up in neither of them for about 5 steps of the port's clock. So look a second time. */
void ebm_uart_flush(void)
{
    if (!ready) return;
    do {
        while (SENDING) {}
        delay_us(moment);
    } while (SENDING);
}

/* If nobody has fetched 128 bytes and one more comes in, the chip writes over the oldest. From then on it gives them out in the wrong order, and the
 * S3 and C3 also everything that follows. So this throws all of them away. Returns 1 if it had to. */
static int too_late(void)
{
    if (!(UART(0x04u) & OVERFLOW)) return 0;
    forget();
    ++lost;
    return 1;
}

u32 ebm_uart_avail(void)
{
    if (!ready || too_late()) return 0u;
#if defined(LX6)
    /* As Espressif advises for UART-3.17, this goes by the places, and the count only tells whether it is all 128 or none. For that it is good
     * enough, even if it is a bit too low. It comes first, because a byte may arrive in between. */
    const u32 count = counts() & 255u, n = ahead();
    return n ? n : count - 1u < 128u ? 128u : 0u; /* below 0 it goes on at 255 */
#else
    return counts() & 1023u;
#endif
}

u32 ebm_uart_read(u8 *buf, u32 max_len)
{
    const u32 here = ebm_uart_avail(), n = here < max_len ? here : max_len;
    for (u32 i = 0u; i < n; ++i) buf[i] = next();
    return n && too_late() ? 0u : n; /* the one too many can also have come since ebm_uart_avail() */
}

u32 ebm_uart_lost(void)
{
    return lost;
}

void ebm_uart_deinit(void)
{
    if (!ready) return;
    if (tx >= 0) ebm_gpio_out_enable((u32)tx, 0);
#if defined(LX6)
    /* What still waits would come out after the next start, and a reset of this memory can hit UART2 as well. So it goes nowhere, at full speed. */
    UART(0x14u) = 16u;
    ebm_uart_flush();
#endif
    ready = 0;
    CLOCK_GATE &= ~EBM_BIT(5);
}
