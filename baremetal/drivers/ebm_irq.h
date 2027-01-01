/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The chip calls your function: at a fixed rate, or when a pin changes. ESP32-S3, ESP32-C3 and classic ESP32. Add drivers/ebm_irq.c.
 *
 *     static volatile u32 ticks, presses;
 *     static void tick(void *ctx)  { (void)ctx; ++ticks; }
 *     static void press(void *ctx) { (void)ctx; ++presses; }
 *
 *     ebm_timer_irq_start(1000, tick, NULL);                   every 1,000 us
 *     ebm_gpio_pad_cfg(4, 1, 1, 2);                            GPIO4 is an input with a pull-up (gpio_hal.h)
 *     ebm_gpio_irq_attach(4, EBM_IRQ_FALLING, press, NULL);    a button between GPIO4 and GND. It bounces, so one press can count several times
 *
 * Such a function can interrupt your program anywhere:
 * - Keep it short. Your program stands still meanwhile, and the other functions of this kind wait until it is done.
 * - What both use has to be volatile. If that is more than one word, your program puts ebm_irq_off() and ebm_irq_on() around it, or takes a
 *   queue from ebm_spsc.h.
 * - It must not print, and not use float or SIMD.
 * - On the classic ESP32, also put ebm_irq_off() and ebm_irq_on() around try_get(). An interrupt during that read can stop the chip for good
 *   (CPU-3.21 in Espressif's list of its errors). drivers/ebm_uart.h does that itself.
 *
 * This takes timer TG0/T0 and the table of interrupts of the first core. So do irq_start() and irq_test() in ebm.h, the DAC of the classic ESP32,
 * and the self-tests in pcnt_hw.h, smp_ipc.h and rtc_persist.h. Use only one of them at a time, and after it start yours again.
 * radio/rx_timing.h and mcp_rpc take only the timer, so pins still work beside them. */
#ifndef EBM_IRQ_H
#define EBM_IRQ_H

#include "ebm_types.h"

#if !defined(S3) && !defined(C3) && !defined(LX6)
#error "ebm_irq.h is for CHIP=s3, c3 and esp32. On other chips, something else is at these addresses"
#endif

typedef void (*ebm_isr_fn_t)(void *ctx);

/* Calls fn(ctx) every period_us microseconds, for the first time after one period. From 10 us to 71 minutes. Replaces the timer that ran
 * before, also from inside fn, so that the next period can have another length. Returns 0 if the period is too short or fn is missing.
 * A late call does not delay the next ones. But if fn takes longer than a period, or interrupts are off for longer, calls get lost, and the periods
 * begin again from there. */
#define EBM_TIMER_IRQ_MIN_US 10u
int ebm_timer_irq_start(u32 period_us, ebm_isr_fn_t fn, void *ctx);

/* No more calls. Also from inside fn, for a single one. */
void ebm_timer_irq_stop(void);

enum { EBM_IRQ_RISING = 1, EBM_IRQ_FALLING = 2, EBM_IRQ_ANYEDGE = 3 };

/* Calls fn(ctx) when the pin goes high, low, or both. Each pin has one function, and a new one replaces it. This switches the input on. An output
 * of your program stays one, and pulls stay as they are. Returns 0 if fn is missing, or the pin belongs to the flash, to USB or to the serial
 * port of the PC.
 * Each change interrupts your program, also one that you did not ask for. A pulse that is over before fn runs still counts as two.
 * Of several pulses that quick, some get lost.
 * On the classic ESP32, GPIO34 to 39 have no pull-ups, and GPIO36 and 39 see a false pulse whenever the ADC is switched on. */
int ebm_gpio_irq_attach(u32 pin, u32 edge, ebm_isr_fn_t fn, void *ctx);
void ebm_gpio_irq_detach(u32 pin);

/* No interrupts in between, for a few microseconds at most. They wait, and come afterwards. Start or attach nothing in between, because that switches
 * them on again.
 *     const u32 before = ebm_irq_off();
 *     ...
 *     ebm_irq_on(before); */
#if defined(EBM_HOST)
u32 ebm_irq_off(void);
void ebm_irq_on(u32 before);
#elif defined(C3)
static inline u32 ebm_irq_off(void)
{
    u32 before;
    __asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(before) :: "memory");
    return before;
}
static inline void ebm_irq_on(u32 before)
{
    __asm__ volatile ("fence iorw, iorw\n\tcsrs mstatus, %0" :: "r"(before & 8u) : "memory");
}
#else
static inline u32 ebm_irq_off(void)
{
    u32 before;
    __asm__ volatile ("rsil %0, 15" : "=a"(before) :: "memory");
    return before;
}
static inline void ebm_irq_on(u32 before)
{
    __asm__ volatile ("memw\n\twsr.ps %0\n\trsync" :: "a"(before) : "memory");
}
#endif

#endif
