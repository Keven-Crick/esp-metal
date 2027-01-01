/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* How the USB port gets back to USB Serial/JTAG after this program has taken it for the OTG controller. Part of main.c. For programs in RAM only.
 *
 * The chip has one USB transceiver, and TinyUSB takes it from the port that esptool uses. The switch is in the RTC part of the chip, so an ordinary restart keeps it. This
 * is why the way back does not depend on ESP-IDF:
 *   - Before the switch, the RTC watchdog is set to LINK_SECONDS + 5 seconds. Then it resets the whole chip, RTC part and switch included. Nothing feeds it.
 *   - After LINK_SECONDS, or at the letter Q, otg_close() gives the transceiver back and restarts the chip in its ROM loader.
 *     It and watchdog() do what esp-metal's dwc2_otg_s3.c does, register by register. Only the watchdog stays on for another 20 seconds.
 *   - ESP-IDF's crash handler would end with all watchdogs off, this one included. So it is replaced by one that only waits.
 *   - ESP-IDF's restart would keep the switch. So it is replaced by a reset of the whole chip. ESP-IDF calls it if the crash handling itself crashes.
 *   - After a brown-out, ESP-IDF would restart and keep the switch. So its detector is off, like the two other watchdogs (see sdkconfig.otg).
 * We tried abort() and a write to address 0 on both cores, and esp_restart(). Each ended in a reset of the whole chip. */
#include "esp_rom_sys.h"
#include "esp_system.h"

#define LINK_SECONDS 75u /* a stream of 60.5 s, and time to spare. As long as with esp-metal */

#define RD(a)    (*(volatile u32 *)(a))
#define WR(a, v) (*(volatile u32 *)(a) = (v))
#define BIT_(k)  (1u << (k))

#define SYSTEM_RST0  0x600c0020u
#define SYSTEM_RST1  0x600c0024u
#define OTG_UNIT     BIT_(23) /* in RST0 */
#define SERIAL_UNIT  BIT_(10) /* in RST1 */
#define RTC_OPTIONS0 0x60008000u
#define RTC_WDT_CONF 0x60008098u
#define RTC_WDT_HOLD 0x6000809cu
#define RTC_WDT_FEED 0x600080acu
#define RTC_WDT_KEY  0x600080b0u
#define RTC_USB_CONF 0x60008120u
#define RTC_OPTION1  0x6000812cu
#define PHY_TO_OTG    (BIT_(20) | BIT_(19)) /* selected by software, OTG */
#define KEEP_ON_RESET (BIT_(18) | BIT_(17)) /* spare the pads and the OTG controller */
#define EFUSE_WDT    0x60007034u
#define WRAP_CONF    0x60039000u
#define BOTH_LOW     (BIT_(16) | BIT_(14) | BIT_(12))            /* both lines pulled low, so that the PC sees no device */
#define DETACHED     (BIT_(20) | BIT_(19) | BIT_(18) | BOTH_LOW) /* clocks and pads on */
#define DCTL         0x60080804u
#define SOFT_DISCONNECT BIT_(1)

/* Reset the chip, RTC part included, after so many seconds. */
static IRAM_ATTR void watchdog(u32 seconds)
{
    WR(RTC_WDT_KEY, 0x50d83aa1u);
    WR(RTC_WDT_CONF, 0u);
    /* It counts the slow clock, about 136 kHz. The first stage shifts its limit by 1 plus an eFuse value. */
    WR(RTC_WDT_HOLD, seconds * 136000u >> (1u + (RD(EFUSE_WDT) >> 16 & 3u)));
    WR(RTC_WDT_FEED, BIT_(31));
    WR(RTC_WDT_CONF, BIT_(31) | 4u << 28 | 7u << 16 | 7u << 13); /* on, system reset, longest reset pulses */
    WR(RTC_WDT_KEY, 0u);
}

/* Runs on core 0, like TinyUSB's task and interrupt: with interrupts off, nobody else touches the controller. */
static IRAM_ATTR void otg_close(void)
{
    portDISABLE_INTERRUPTS();
    WR(WRAP_CONF, DETACHED);
    WR(DCTL, SOFT_DISCONNECT);
    esp_rom_delay_us(100000);
    WR(SYSTEM_RST1, RD(SYSTEM_RST1) | SERIAL_UNIT);
    WR(SYSTEM_RST1, RD(SYSTEM_RST1) & ~SERIAL_UNIT);
    WR(SYSTEM_RST0, RD(SYSTEM_RST0) | OTG_UNIT);
    /* The reset below spares the RTC part: this switch, the request for the ROM loader and the watchdog. esptool stops the watchdog when it connects. If the port
     * does not come back, nobody does, and 20 seconds from here the whole chip is reset once more. */
    WR(RTC_USB_CONF, RD(RTC_USB_CONF) & ~(PHY_TO_OTG | KEEP_ON_RESET));
    WR(RTC_OPTION1, 1u);
    watchdog(20u);
    WR(RTC_OPTIONS0, RD(RTC_OPTIONS0) | BIT_(31));
    for (;;) {}
}

/* The linker puts this in the place of ESP-IDF's esp_panic_handler (--wrap). Right before it is called, ESP-IDF's panic_handler() has set the RTC watchdog to 10 seconds,
 * with a reset of the whole chip, and has stopped the other core. So all that is left to do is to let it happen. */
void __wrap_esp_panic_handler(void *info);
IRAM_ATTR void __wrap_esp_panic_handler(void *info)
{
    (void)info;
    for (;;) {}
}

/* The same for esp_restart_noos(), where esp_restart() and panic_restart() end. */
void __wrap_esp_restart_noos(void);
IRAM_ATTR void __wrap_esp_restart_noos(void)
{
    portDISABLE_INTERRUPTS();
    watchdog(1u);
    for (;;) {}
}
