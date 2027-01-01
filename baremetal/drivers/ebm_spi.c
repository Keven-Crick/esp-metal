/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_spi.h"
#include "gpio_hal.h"

#define SPI(x) EBM_REG(0x60024000u + (x))
#define START  EBM_BIT(24)
#define TAKE   EBM_BIT(23) /* SPI takes new settings over only when told to */
#define BLOCK  64u         /* bytes in its buffer */
#define SOURCE_HZ (CPU_MHZ == 40 ? 40000000u : 80000000u)
#if defined(S3)
#define CLOCK_GATE EBM_REG(0x600c0018u)
#define RESET      EBM_REG(0x600c0020u)
enum { SCK_SIGNAL = 101, MISO_SIGNAL = 102, MOSI_SIGNAL = 103 };
#else
#define CLOCK_GATE EBM_REG(0x600c0010u)
#define RESET      EBM_REG(0x600c0018u)
enum { SCK_SIGNAL = 63, MISO_SIGNAL = 64, MOSI_SIGNAL = 65 };
#endif

static int ready, sck, mosi, cs;

/* All pins but those of the flash and USB. */
static int usable(int pin)
{
#if defined(S3)
    static const u32 those[2] = { 0x0027ffffu, 0x0001fffeu }; /* 0 to 18, 21, 33 to 48 */
#else
    static const u32 those[1] = { 0x003007ffu };              /* 0 to 10, 20, 21 */
#endif
    return (u32)pin <= EBM_GPIO_MAX && those[(u32)pin / 32u] >> (u32)pin % 32u & 1u;
}

/* A digital input. It stays on if the pin becomes an output, so that ebm_gpio_read() shows what it does. */
static void take(int pin, int pull_up)
{
#if defined(S3)
    /* an analog pin belongs to another part of the chip, and a USB reset does not change that */
    EBM_REG(0x60008904u) |= EBM_BIT(31);
    if (pin <= 21) EBM_REG(0x60008484u + 4u * (u32)pin) &= ~(EBM_BIT(19) | EBM_BIT(27) | EBM_BIT(28));
#endif
    ebm_gpio_out_enable((u32)pin, 0);
    ebm_gpio_route_out((u32)pin, EBM_GPIO_SIMPLE, 1); /* or that does not count: the S3 starts programs in RAM with GPIO38 to 40 as outputs for USB */
    ebm_gpio_pad_cfg((u32)pin, 1, pull_up, 2u);
    ebm_gpio_set_open_drain((u32)pin, 0);
}

static void drive(int pin, u32 signal)
{
    ebm_gpio_route_out((u32)pin, signal, 1);
    ebm_gpio_out_enable((u32)pin, 1);
}

/* The clock is divided by a * b, with a from 1 to 16 and b from 2 to 64. Returns the smallest product from `by` on. */
static u32 divide(u32 by, u32 *setting)
{
    u32 best = ~0u;
    for (u32 a = 1u; a <= 16u; ++a) {
        const u32 b = (by + a - 1u) / a;
        if (b < 2u || b > 64u || a * b >= best) continue;
        best = a * b;
        *setting = (a - 1u) << 18 | (b - 1u) << 12 | (b / 2u - 1u) << 6 | (b - 1u);
    }
    return best;
}

/* Waits for a bit of the command register. 64 bytes take 7 ms at the slowest clock. */
static int done(u32 bit)
{
    SPI(0x00u) = bit;
    for (const u32 begin = cycles(); SPI(0x00u) & bit;) if (cycles() - begin > CPU_MHZ * 20000u) return 0;
    return 1;
}

u32 ebm_spi_init(int sck_pin, int mosi_pin, int miso_pin, int cs_pin, u32 hz, u32 mode)
{
    if (!usable(sck_pin) || (mosi_pin >= 0 && !usable(mosi_pin)) || (miso_pin >= 0 && !usable(miso_pin))) return 0u;
    if (cs_pin >= 0 && !usable(cs_pin)) return 0u;
    if (sck_pin == mosi_pin || sck_pin == miso_pin || sck_pin == cs_pin || (mosi_pin < 0 && miso_pin < 0)) return 0u;
    if (cs_pin >= 0 && (cs_pin == mosi_pin || cs_pin == miso_pin)) return 0u;
    if (hz < (SOURCE_HZ + 1023u) / 1024u || mode > 3u) return 0u;
    u32 setting = EBM_BIT(31), by = 1u; /* not divided at all */
    if (hz < SOURCE_HZ) by = divide((SOURCE_HZ + hz - 1u) / hz, &setting);

    ebm_spi_deinit();
    CLOCK_GATE |= EBM_BIT(6);
    RESET |= EBM_BIT(6);
    RESET &= ~EBM_BIT(6);
    SPI(0xe8u) = (CPU_MHZ == 40 ? 0u : EBM_BIT(2)) | 3u;
    SPI(0x0cu) = setting;
    SPI(0x10u) = EBM_BIT(28) | EBM_BIT(27) | 1u | (mode == 1u || mode == 2u ? EBM_BIT(9) : 0u); /* both directions at once */
    SPI(0x20u) = 0x3fu | (mode > 1u ? EBM_BIT(29) : 0u); /* none of its own chip selects, and the level of the clock at rest */
    (void)done(TAKE);

    if (cs_pin >= 0) {
        take(cs_pin, 1);
        ebm_gpio_write((u32)cs_pin, 1);
        drive(cs_pin, EBM_GPIO_SIMPLE);
    }
    take(sck_pin, 0);
    drive(sck_pin, SCK_SIGNAL);
    if (miso_pin >= 0) {
        take(miso_pin, 1);
        ebm_gpio_route_in(MISO_SIGNAL, (u32)miso_pin);
    } else {
        ebm_gpio_route_in_const(MISO_SIGNAL, 1);
    }
    if (mosi_pin >= 0) {
        take(mosi_pin, 0);
        drive(mosi_pin, MOSI_SIGNAL);
    }
    sck = sck_pin;
    mosi = mosi_pin;
    cs = cs_pin;
    ready = 1;
    return SOURCE_HZ / by;
}

int ebm_spi_xfer(const u8 *tx, u8 *rx, u32 len)
{
    int ok = ready;
    if (ok && cs >= 0) ebm_gpio_write((u32)cs, 0);
    for (u32 at = 0u; ok && at < len; at += BLOCK) {
        const u32 n = len - at < BLOCK ? len - at : BLOCK;
        for (u32 i = 0u; i < n; i += 4u) {
            u32 word = 0u;
            for (u32 k = 0u; k < 4u && i + k < n; ++k) word |= (tx ? tx[at + i + k] : 0xffu) << 8u * k;
            SPI(0x98u + i) = word;
        }
        SPI(0x1cu) = 8u * n - 1u;
        SPI(0x30u) = 7u << 29; /* empties the queues between the buffer and the pins */
        SPI(0x30u) = 0u;
        ok = done(TAKE) && done(START);
        for (u32 i = 0u; rx && i < n; i += 4u) {
            const u32 word = SPI(0x98u + i);
            for (u32 k = 0u; k < 4u && i + k < n; ++k) rx[at + i + k] = (u8)(word >> 8u * k);
        }
    }
    if (ready && cs >= 0) ebm_gpio_write((u32)cs, 1);
    return ok;
}

void ebm_spi_deinit(void)
{
    if (!ready) return;
    ready = 0;
    ebm_gpio_out_enable((u32)sck, 0);
    if (mosi >= 0) ebm_gpio_out_enable((u32)mosi, 0);
    if (cs >= 0) ebm_gpio_out_enable((u32)cs, 0);
    CLOCK_GATE &= ~EBM_BIT(6);
}
