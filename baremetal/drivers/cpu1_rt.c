/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Persistent CPU1 worker runtime for ESP32-S3 and classic ESP32 (LX6).
 * Non-colliding with core/multicore.c one-shot self-test. */
#include "cpu1_rt.h"

#if defined(S3) || defined(LX6)

#if defined(S3)
#define RT_APP_CTRL  0x600c0000u
#define RT_APP_BOOT  0x600c0004u
#define RT_RTC_STALL 0x600080bcu
#define RT_APP_STALL RT_APP_CTRL
#else
#define RT_APP_RESET 0x3ff0002cu
#define RT_APP_CLOCK 0x3ff00030u
#define RT_APP_STALL 0x3ff00034u
#define RT_APP_BOOT  0x3ff00038u
#define RT_RTC_STALL 0x3ff480acu
#endif

extern void ebm_cpu1_rt_entry(void);

static volatile ebm_cpu1_fn_t g_cpu1_fn;
static volatile u32 g_cpu1_started;

static void rt_hold_cpu1(void)
{
#if defined(S3)
    EBM_REG(RT_APP_CTRL) = 7u; /* reset + clock + runstall */
#else
    EBM_REG(RT_APP_STALL) = 1u;
    EBM_REG(RT_APP_RESET) = 1u;
    EBM_REG(RT_APP_CLOCK) = 1u;
#endif
    ebm_memw();
}

void ebm_cpu1_rt_trampoline(void)
{
    g_cpu1_started = 1u;
    ebm_memw();
    ebm_cpu1_fn_t fn = g_cpu1_fn;
    if (fn) fn();
    for (;;) {
        __asm__ volatile ("waiti 15");
    }
}

int ebm_cpu1_start(ebm_cpu1_fn_t fn)
{
    if (!fn) return 0;
    rt_hold_cpu1();
    /* Clear RTC 0x86 stall key high bits (same TRM path as core/multicore.c). */
    EBM_REG(RT_RTC_STALL) &= ~(63u << 20);
    g_cpu1_fn = fn;
    g_cpu1_started = 0u;
    EBM_REG(RT_APP_BOOT) = (u32)(uptr)ebm_cpu1_rt_entry;
    ebm_memw();
    delay_us(50);

#if defined(S3)
    EBM_REG(RT_APP_CTRL) = 3u; /* release reset while stalled */
    ebm_memw();
    EBM_REG(RT_APP_CTRL) = 2u; /* release runstall */
#else
    EBM_REG(RT_APP_RESET) = 0u;
    ebm_memw();
    EBM_REG(RT_APP_STALL) = 0u;
#endif
    ebm_memw();

    u32 t0 = cycles();
    while (!g_cpu1_started) {
        if ((u32)(cycles() - t0) >= 100000u * (u32)CPU_MHZ) {
            ebm_cpu1_stop();
            return 0;
        }
    }
    ebm_memw();
    return 1;
}

void ebm_cpu1_stop(void)
{
    rt_hold_cpu1();
    EBM_REG(RT_APP_BOOT) = 0u;
    g_cpu1_fn = NULL;
    ebm_memw();
}

u32 ebm_cpu1_started_flag(void)
{
    return g_cpu1_started;
}

#else

int ebm_cpu1_start(ebm_cpu1_fn_t fn) { (void)fn; return 0; }
void ebm_cpu1_stop(void) {}
u32 ebm_cpu1_started_flag(void) { return 0u; }

#endif
