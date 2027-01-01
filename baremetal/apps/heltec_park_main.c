/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Keeps a Heltec WiFi LoRa 32 V4.3 off the air. Its stock firmware transmits LoRa by
 * itself, so this image replaces it between tests: it cuts the front end's power and holds the
 * SX1262 in reset. SPI is never set up, so no radio command can be sent.
 * It prints one status line at the start and again whenever the host sends something. It keeps
 * reading that input because unread bytes have left an ESP32-C5 deaf to its host until a full reset. */
#include "gpio_hal.h"
#include "sx1262_rx.h"

#define PAD_HOLD 0x600080d8u /* bit n locks GPIO n at its level, for GPIO0 to GPIO21 */
#define DIG_PAD_HOLD 0x600080dcu /* bit n locks GPIO n + 21, for GPIO22 to GPIO48 */
#define USB_DATA 0x60038000u
#define USB_CONF 0x60038004u /* bit 0: send, bit 1: room for another byte, bit 2: input waiting */

/* Same registers as core/boot.c, which stays as it is so that the verified images keep their hashes. */
static u32 watchdogs_off(void)
{
    u32 bad = 0u;
    EBM_REG(0x600c0018u) |= EBM_BIT(13) | EBM_BIT(15); /* TIMG0 and TIMG1: clock on, */
    EBM_REG(0x600c0020u) &= ~(EBM_BIT(13) | EBM_BIT(15)); /* reset off */
    for (u32 timg = 0x6001f000u; timg <= 0x60020000u; timg += 0x1000u) {
        EBM_REG(timg + 0x64u) = 0x50d83aa1u;
        EBM_REG(timg + 0x48u) &= ~(EBM_BIT(31) | EBM_BIT(14));
        EBM_REG(timg + 0x64u) = 0u;
        bad |= EBM_REG(timg + 0x48u) & (EBM_BIT(31) | EBM_BIT(14));
    }
    EBM_REG(0x600080b0u) = 0x50d83aa1u; /* RTC watchdog */
    EBM_REG(0x60008098u) &= ~(EBM_BIT(31) | EBM_BIT(12));
    EBM_REG(0x600080b0u) = 0u;
    bad |= EBM_REG(0x60008098u) & (EBM_BIT(31) | EBM_BIT(12));
    EBM_REG(0x600080b8u) = 0x8f1d312au; /* super watchdog */
    EBM_REG(0x600080b4u) = (EBM_REG(0x600080b4u) & ~(EBM_BIT(31) | EBM_BIT(29) | EBM_BIT(28))) | EBM_BIT(30);
    EBM_REG(0x600080b8u) = 0u;
    bad |= ~EBM_REG(0x600080b4u) & EBM_BIT(30);
    return bad;
}

/* Gives up on a byte after a short while, so a missing reader cannot stop the board from parking.
 * The whole line fits one 64-byte USB packet. */
static void say(const char *s)
{
    for (; *s; ++s) {
        for (u32 spin = 0u; spin < 100000u && !(EBM_REG(USB_CONF) & 2u); ++spin) {}
        EBM_REG(USB_DATA) = (u8)*s;
    }
}

void boot(void)
{
    static const struct { u8 pin, level; } park[] = {
        { EBM_HELTEC_V43_VFEM_CTRL, 0u }, /* front end power off */
        { EBM_HELTEC_V43_PA_CSD,    0u }, /* front end disabled */
        { EBM_HELTEC_V43_PA_CTX,    0u }, /* not in transmit mode */
        { EBM_HELTEC_V42_PA_CPS,    0u }, /* the same on V4.2 */
        { EBM_HELTEC_V43_LORA_RST,  0u }, /* SX1262 held in reset */
        { EBM_HELTEC_V43_LORA_NSS,  1u }, /* and not selected */
    };
    const u32 n = sizeof(park) / sizeof(park[0]);
    for (u32 i = 0u; i < n; ++i) ebm_gpio_simple_out(park[i].pin, park[i].level);
    /* The stock firmware locks amplifier pins, and a USB reset keeps the lock. Every pin has its
     * safe level by now, so unlocking cannot switch anything on. */
    const u32 locks = EBM_BIT(EBM_HELTEC_V43_VFEM_CTRL) | EBM_BIT(EBM_HELTEC_V43_PA_CSD) | EBM_BIT(EBM_HELTEC_V43_PA_CTX)
                    | EBM_BIT(EBM_HELTEC_V43_LORA_RST) | EBM_BIT(EBM_HELTEC_V43_LORA_NSS);
    const u32 dig_locks = EBM_BIT(EBM_HELTEC_V42_PA_CPS - 21u);
    EBM_REG(PAD_HOLD) &= ~locks;
    EBM_REG(DIG_PAD_HOLD) &= ~dig_locks;
    const u32 wdt = watchdogs_off();
    for (;;) {
        u32 bad = wdt | (EBM_REG(PAD_HOLD) & locks) | (EBM_REG(DIG_PAD_HOLD) & dig_locks);
        for (u32 i = 0u; i < n; ++i) bad |= (u32)ebm_gpio_read(park[i].pin) ^ park[i].level;
        say("PARKED heltec-v4.3: front end off, SX1262 in reset, ok=");
        say(bad ? "0\n" : "1\n");
        EBM_REG(USB_CONF) = 1u;
        while (!(EBM_REG(USB_CONF) & 4u)) {}
        while (EBM_REG(USB_CONF) & 4u) (void)EBM_REG(USB_DATA);
    }
}
