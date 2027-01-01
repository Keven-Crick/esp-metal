/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Dual-Core Hardware SMP IPC (FROM_CPU_INTR Level-1 ASM ISRs),
 * Xtensa S32C1I Hardware Atomic CAS + Non-Atomic Race Negative Control,
 * and True 1-Core vs 2-Core Parallel Compute Speedup (ESP32-S3 & Classic ESP32 LX6). */
#include "smp_ipc.h"
#include "ebm_telemetry.h"

#if !defined(EBM_HOST) && (defined(S3) || defined(LX6))
#include "ebm.h"
#include "cpu1_rt.h"
#endif

/* Shared ISR state globals (defined on all targets so host builds link cleanly). */
volatile u32 g_smp_pro_pong_cyc;
volatile u32 g_smp_pro_pong_flag;
volatile u32 g_smp_pro_irq_count;
volatile u32 g_smp_app_irq_count;

volatile u32 g_pcnt_irq_fires;
volatile u32 g_pcnt_irq_cnt_snap;
volatile u32 g_pcnt_irq_status_snap;

/* Deterministic self-contained compute block: generates 256 signed 16-bit samples,
 * applies exact 32-bit widened delta + zigzag, and folds with Castagnoli CRC-32C. */
__attribute__((noinline))
u32 ebm_smp_compute_block(u32 block_id)
{
    u32 x = 0x51a70001u ^ (block_id * 0x9e3779b9u);
    i32 prev = 0;
    u32 c = 0xffffffffu;
    for (u32 i = 0u; i < 256u; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        i32 cur = (i32)(i16)(u16)(x >> 16);
        i32 d = cur - prev;
        prev = cur;
        u32 u = (u32)(d < 0 ? (-2 * d - 1) : (2 * d));
        u8 b[4] = {
            (u8)(u & 0xffu),
            (u8)((u >> 8) & 0xffu),
            (u8)((u >> 16) & 0xffu),
            (u8)((u >> 24) & 0xffu)
        };
        c = ebm_crc32c_update(c, b, 4u);
    }
    return ~c;
}

u32 ebm_smp_fold_blocks(const u32 *block_crcs, u32 count)
{
    u32 c = 0xffffffffu;
    for (u32 i = 0u; i < count; ++i) {
        u32 w = block_crcs[i];
        u8 b[4] = {
            (u8)(w & 0xffu),
            (u8)((w >> 8) & 0xffu),
            (u8)((w >> 16) & 0xffu),
            (u8)((w >> 24) & 0xffu)
        };
        c = ebm_crc32c_update(c, b, 4u);
    }
    return ~c;
}

void ebm_u32_sort(u32 *arr, u32 n)
{
    for (u32 gap = n >> 1; gap > 0u; gap >>= 1) {
        for (u32 i = gap; i < n; ++i) {
            u32 tmp = arr[i];
            u32 j = i;
            while (j >= gap && arr[j - gap] > tmp) {
                arr[j] = arr[j - gap];
                j -= gap;
            }
            arr[j] = tmp;
        }
    }
}

#if !defined(EBM_HOST) && (defined(S3) || defined(LX6))

#if defined(S3)
#define SMP_FROM_CPU0_REG     0x600c0030u
#define SMP_FROM_CPU1_REG     0x600c0034u
#define SMP_PRO_FROM1_MAP     0x600c2140u
#define SMP_APP_FROM0_MAP     0x600c293cu
#define SMP_PRO_FROM0_MAP     0x600c213cu
#define SMP_APP_FROM1_MAP     0x600c2940u
#else /* LX6 */
#define SMP_FROM_CPU0_REG     0x3ff000dcu
#define SMP_FROM_CPU1_REG     0x3ff000e0u
#define SMP_PRO_FROM1_MAP     0x3ff00168u
#define SMP_APP_FROM0_MAP     0x3ff00278u
#define SMP_PRO_FROM0_MAP     0x3ff00164u
#define SMP_APP_FROM1_MAP     0x3ff0027cu
#endif

extern const unsigned char ebm_vectors[];
extern const unsigned char ebm_smp_app_vectors[];
extern u32  ebm_s32c1i_inc_loop(volatile u32 *addr, u32 iters);
extern void ebm_nonatomic_inc_loop(volatile u32 *addr, u32 iters);
#if defined(LX6)
extern const u32 ebm_smp_pic_begin[];
extern const u32 ebm_smp_pic_end[];
extern u32 ebm_smp_pic_entry(u32 block_id);
typedef u32 (*ebm_smp_block_fn_t)(u32);
static volatile ebm_smp_block_fn_t g_lx6_sram0_fn;
#define LX6_SRAM0_STAGE_ADDR 0x40098000u
#endif

static u32 g_rtt_buf[EBM_SMP_PING_COUNT];
static u32 g_par_crc_1c[EBM_SMP_PAR_BLOCKS];
static u32 g_par_crc_2c[EBM_SMP_PAR_BLOCKS];

static volatile u32 g_atomic_counter;
static volatile u32 g_race_counter;
static volatile u32 g_app_cas_retries;

/* Synchronization mailboxes between PRO_CPU and APP_CPU */
static volatile u32 g_phase_app_ready;
static volatile u32 g_phase_go;
static volatile u32 g_phase_app_done;

static u32 div_x1000(u32 num, u32 den)
{
    if (den == 0u) return 0u;
    u64 n = (u64)num * 1000u;
    u32 hi = (u32)(n >> 32);
    u32 lo = (u32)n;
    u64 rem = 0u;
    u32 q = 0u;
    for (u32 i = 0u; i < 64u; ++i) {
        u32 top = (hi >> 31) & 1u;
        hi = (hi << 1) | (lo >> 31);
        lo <<= 1;
        rem = (rem << 1) | (u64)top;
        if (i >= 32u) q <<= 1;
        if (rem >= (u64)den) {
            rem -= (u64)den;
            if (i >= 32u) q |= 1u;
            else return 0xffffffffu;
        }
    }
    return q;
}

static void smp_app_worker(void)
{
    /* ---- Phase 1: Install APP_CPU Level-1 ASM vector table & handle 1,000 FROM_CPU_0 IRQs ---- */
    u32 tmp;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(tmp) : "a"(0u) : "memory");
    __asm__ volatile ("wsr %0, vecbase\n\twsr %1, intenable\n\trsync"
                      :: "a"(ebm_smp_app_vectors), "a"(EBM_BIT(9)) : "memory");

    g_phase_app_ready = 1u;
    ebm_memw();

    for (;;) {
        __asm__ volatile ("rsil %0, 1" : "=a"(tmp) :: "memory");
        if (g_smp_app_irq_count >= EBM_SMP_PING_COUNT) {
            __asm__ volatile ("wsr %1, intenable\n\trsil %0, 15\n\trsync"
                              : "=&a"(tmp) : "a"(0u) : "memory");
            break;
        }
        /* Atomically sets PS.INTLEVEL=0 and sleeps until FROM_CPU_0 IRQ fires. */
        __asm__ volatile ("waiti 0" ::: "memory");
    }

    /* ---- Phase 2A: S32C1I Hardware Atomic CAS 100,000 increments ---- */
    g_phase_app_ready = 2u;
    ebm_memw();
    while (g_phase_go < 2u) {}
    ebm_memw();
    g_app_cas_retries = ebm_s32c1i_inc_loop(&g_atomic_counter, EBM_SMP_CAS_ITERS);
    ebm_memw();
    g_phase_app_done = 2u;
    ebm_memw();

    /* ---- Phase 2B: Intentional Non-Atomic RMW Race Negative Control ---- */
    g_phase_app_ready = 3u;
    ebm_memw();
    while (g_phase_go < 3u) {}
    ebm_memw();
    ebm_nonatomic_inc_loop(&g_race_counter, EBM_SMP_CAS_ITERS);
    ebm_memw();
    g_phase_app_done = 3u;
    ebm_memw();

    /* ---- Phase 3: Parallel Compute Second Half (blocks 128..255) ---- */
    g_phase_app_ready = 4u;
    ebm_memw();
    while (g_phase_go < 4u) {}
    ebm_memw();
#if defined(LX6)
    {
        ebm_smp_block_fn_t fn = g_lx6_sram0_fn;
        for (u32 b = EBM_SMP_PAR_BLOCKS / 2u; b < EBM_SMP_PAR_BLOCKS; ++b) {
            g_par_crc_2c[b] = fn(b);
        }
    }
#else
    for (u32 b = EBM_SMP_PAR_BLOCKS / 2u; b < EBM_SMP_PAR_BLOCKS; ++b) {
        g_par_crc_2c[b] = ebm_smp_compute_block(b);
    }
#endif
    ebm_memw();
    g_phase_app_done = 4u;
    ebm_memw();
}

static int wait_val(volatile u32 *ptr, u32 target, u32 timeout_ms)
{
    u32 t0 = cycles();
    u32 limit = timeout_ms * 1000u * (u32)CPU_MHZ;
    while (*ptr != target) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    ebm_memw();
    return 1;
}

int ebm_smp_run_suite(ebm_smp_suite_t *out)
{
    if (!out) return 0;
    u8 *p = (u8 *)out;
    for (u32 i = 0u; i < sizeof(*out); ++i) p[i] = 0u;

    /* Mask PRO_CPU interrupts & clear any pending FROM_CPU_0/1 lines. */
    u32 old_ps;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old_ps) : "a"(0u) : "memory");
    EBM_REG(SMP_FROM_CPU0_REG) = 0u;
    EBM_REG(SMP_FROM_CPU1_REG) = 0u;
    ebm_memw();

    /* Route FROM_CPU_0 -> APP_CPU int 9, FROM_CPU_1 -> PRO_CPU int 9 (unroute cross pairs). */
    EBM_REG(SMP_PRO_FROM0_MAP) = 16u;
    EBM_REG(SMP_PRO_FROM1_MAP) = 9u;
    EBM_REG(SMP_APP_FROM0_MAP) = 9u;
    EBM_REG(SMP_APP_FROM1_MAP) = 16u;
    ebm_memw();

    g_smp_pro_pong_cyc = 0u;
    g_smp_pro_pong_flag = 0u;
    g_smp_pro_irq_count = 0u;
    g_smp_app_irq_count = 0u;
    g_phase_app_ready = 0u;
    g_phase_go = 0u;
    g_phase_app_done = 0u;
    g_atomic_counter = 0u;
    g_race_counter = 0u;
    g_app_cas_retries = 0u;
    ebm_memw();

    /* Install PRO_CPU Level-1 ASM vector table (keep masked first for negative control). */
    __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_smp_pro_vectors) : "memory");

    /* Negative control: assert FROM_CPU_1 while PRO_CPU is masked -> MUST receive 0 IRQs. */
    EBM_REG(SMP_FROM_CPU1_REG) = 1u;
    ebm_memw();
    delay_us(50u);
    out->masked_spurious = g_smp_pro_irq_count;
    EBM_REG(SMP_FROM_CPU1_REG) = 0u;
    ebm_memw();
    out->masked_neg_ok = (out->masked_spurious == 0u) ? 1 : 0;

    /* ---- Phase 3A (Single-Core Baseline): Run BEFORE launching APP_CPU while APP_CPU is
     * hardware-stalled so zero peer DRAM traffic perturbs the 1-core wall-clock timing! ---- */
#if defined(LX6)
    /* Stage byte-identical position-independent compute leaf into SRAM0 (0x40098000) for APP_CPU
     * while PRO_CPU executes the exact same leaf from SRAM1, so that each core fetches from its own
     * SRAM bank (1.9996x). From one bank this leaf reaches 1.97x and ebm_smp_compute_block() 1.11x. */
    {
        u32 n_words = (u32)((uptr)ebm_smp_pic_end - (uptr)ebm_smp_pic_begin) >> 2;
        volatile u32 *dst = (volatile u32 *)(uptr)LX6_SRAM0_STAGE_ADDR;
        for (u32 i = 0u; i < n_words; ++i) dst[i] = ebm_smp_pic_begin[i];
        __asm__ volatile ("memw\n\tisync" ::: "memory");
        u32 entry_off = (u32)((uptr)ebm_smp_pic_entry - (uptr)ebm_smp_pic_begin);
        g_lx6_sram0_fn = (ebm_smp_block_fn_t)(uptr)(LX6_SRAM0_STAGE_ADDR + entry_off);
        ebm_memw();
    }
    {
        u32 t1c = cycles();
        for (u32 b = 0u; b < EBM_SMP_PAR_BLOCKS; ++b) {
            g_par_crc_1c[b] = ebm_smp_pic_entry(b);
        }
        out->par_1c_cyc = cycles() - t1c;
        out->par_1c_digest = ebm_smp_fold_blocks(g_par_crc_1c, EBM_SMP_PAR_BLOCKS);
    }
#else
    {
        u32 t1c = cycles();
        for (u32 b = 0u; b < EBM_SMP_PAR_BLOCKS; ++b) {
            g_par_crc_1c[b] = ebm_smp_compute_block(b);
        }
        out->par_1c_cyc = cycles() - t1c;
        out->par_1c_digest = ebm_smp_fold_blocks(g_par_crc_1c, EBM_SMP_PAR_BLOCKS);
    }
#endif

    /* Launch persistent APP_CPU worker. */
    if (!ebm_cpu1_start(smp_app_worker)) {
        __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_vectors) : "memory");
        return 0;
    }
    if (!wait_val(&g_phase_app_ready, 1u, 200u)) {
        ebm_cpu1_stop();
        __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_vectors) : "memory");
        return 0;
    }
    /* Brief settle so APP_CPU is parked in waiti 0 before ping 0. */
    delay_us(50u);

    /* Unmask Level-1 interrupt 9 on PRO_CPU (PS = 0: INTLEVEL=0, EXCM=0, UM=0). */
    __asm__ volatile ("wsr %0, intenable\n\tmemw\n\twsr %1, ps\n\trsync"
                      :: "a"(EBM_BIT(9)), "a"(0u) : "memory");

    /* ---- Phase 1: 1,000 Hardware FROM_CPU_INTR Round-Trip Ping-Pongs ---- */
    u32 timeouts = 0u;
    u32 to_cyc = 50000u * (u32)CPU_MHZ;
    for (u32 k = 0u; k < EBM_SMP_PING_COUNT; ++k) {
        g_smp_pro_pong_flag = 0u;
        ebm_memw();
        u32 t0 = cycles();
        EBM_REG(SMP_FROM_CPU0_REG) = 1u;
        ebm_memw();
        while (!g_smp_pro_pong_flag) {
            if ((u32)(cycles() - t0) >= to_cyc) {
                timeouts++;
                break;
            }
        }
        g_rtt_buf[k] = (u32)(g_smp_pro_pong_cyc - t0);
    }

    /* Mask PRO_CPU interrupts again before Phases 2 & 3. */
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old_ps) : "a"(0u) : "memory");
    EBM_REG(SMP_FROM_CPU0_REG) = 0u;
    EBM_REG(SMP_FROM_CPU1_REG) = 0u;
    ebm_memw();

    out->ping_count = EBM_SMP_PING_COUNT;
    out->pro_irq_count = g_smp_pro_irq_count;
    out->app_irq_count = g_smp_app_irq_count;
    out->ping_timeouts = timeouts;

    ebm_u32_sort(g_rtt_buf, EBM_SMP_PING_COUNT);
    out->rtt_min_cyc = g_rtt_buf[0];
    out->rtt_med_cyc = g_rtt_buf[EBM_SMP_PING_COUNT / 2u];
    out->rtt_p95_cyc = g_rtt_buf[(EBM_SMP_PING_COUNT * 95u) / 100u];
    out->rtt_max_cyc = g_rtt_buf[EBM_SMP_PING_COUNT - 1u];

    /* ---- Phase 2A: S32C1I Hardware Atomic CAS Stress (100,000 x 2 = 200,000 exact) ---- */
    int p2a_ok = wait_val(&g_phase_app_ready, 2u, 200u);
    if (p2a_ok) {
        u32 t0 = cycles();
        g_phase_go = 2u;
        ebm_memw();
        out->atomic_retries_c0 = ebm_s32c1i_inc_loop(&g_atomic_counter, EBM_SMP_CAS_ITERS);
        p2a_ok = wait_val(&g_phase_app_done, 2u, 2000u);
        out->atomic_cyc = cycles() - t0;
        out->atomic_sum = g_atomic_counter;
        out->atomic_retries_c1 = g_app_cas_retries;
    }

    /* ---- Phase 2B: Non-Atomic RMW Race Negative Control (proves true physical concurrency) ---- */
    int p2b_ok = wait_val(&g_phase_app_ready, 3u, 200u);
    if (p2b_ok) {
        u32 t0 = cycles();
        g_phase_go = 3u;
        ebm_memw();
        ebm_nonatomic_inc_loop(&g_race_counter, EBM_SMP_CAS_ITERS);
        p2b_ok = wait_val(&g_phase_app_done, 3u, 2000u);
        out->race_cyc = cycles() - t0;
        out->race_sum = g_race_counter;
        out->race_lost = (2u * EBM_SMP_CAS_ITERS > out->race_sum)
                       ? (2u * EBM_SMP_CAS_ITERS - out->race_sum) : 0u;
    }

    /* ---- Phase 3B: True 2-Core Parallel Compute (PRO_CPU: 0..127, APP_CPU: 128..255) ---- */
    int p3_ok = wait_val(&g_phase_app_ready, 4u, 200u);
    if (p3_ok) {
        u32 t0 = cycles();
        g_phase_go = 4u;
        ebm_memw();
        for (u32 b = 0u; b < EBM_SMP_PAR_BLOCKS / 2u; ++b) {
#if defined(LX6)
            g_par_crc_2c[b] = ebm_smp_pic_entry(b);
#else
            g_par_crc_2c[b] = ebm_smp_compute_block(b);
#endif
        }
        p3_ok = wait_val(&g_phase_app_done, 4u, 2000u);
        out->par_2c_cyc = cycles() - t0;
        out->par_2c_digest = ebm_smp_fold_blocks(g_par_crc_2c, EBM_SMP_PAR_BLOCKS);
        out->par_speedup_x1000 = div_x1000(out->par_1c_cyc, out->par_2c_cyc);
    }

    /* Clean shutdown: stall APP_CPU, unmap FROM_CPU routes, restore standard VECBASE. */
    ebm_cpu1_stop();
    EBM_REG(SMP_PRO_FROM1_MAP) = 16u;
    EBM_REG(SMP_APP_FROM0_MAP) = 16u;
    EBM_REG(SMP_FROM_CPU0_REG) = 0u;
    EBM_REG(SMP_FROM_CPU1_REG) = 0u;
    __asm__ volatile ("wsr %0, vecbase\n\trsync" :: "a"(ebm_vectors) : "memory");
    ebm_memw();

    out->ok = (out->masked_neg_ok &&
               timeouts == 0u &&
               out->pro_irq_count == EBM_SMP_PING_COUNT &&
               out->app_irq_count == EBM_SMP_PING_COUNT &&
               out->rtt_min_cyc > 0u &&
               p2a_ok &&
               out->atomic_sum == 2u * EBM_SMP_CAS_ITERS &&
               p2b_ok &&
               out->race_sum < 2u * EBM_SMP_CAS_ITERS &&
               p3_ok &&
               out->par_1c_digest == out->par_2c_digest &&
               out->par_speedup_x1000 >= 1700u) ? 1 : 0;
    return out->ok;
}

#else

int ebm_smp_run_suite(ebm_smp_suite_t *out)
{
    if (out) out->ok = 0;
    return 0;
}

#endif
