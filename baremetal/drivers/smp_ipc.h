/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Dual-Core Hardware SMP IPC (FROM_CPU_INTR Level-1 ASM ISRs),
 * Xtensa S32C1I Hardware Atomic CAS + Non-Atomic Race Negative Control,
 * and True 1-Core vs 2-Core Parallel Compute Speedup (ESP32-S3 & Classic ESP32 LX6). */
#ifndef EBM_SMP_IPC_H
#define EBM_SMP_IPC_H

#include "ebm_types.h"

#define EBM_SMP_PING_COUNT   1000u
#define EBM_SMP_CAS_ITERS    100000u
#define EBM_SMP_PAR_BLOCKS   256u

typedef struct {
    int ok;
    int masked_neg_ok;
    u32 masked_spurious;
    u32 ping_count;
    u32 pro_irq_count;
    u32 app_irq_count;
    u32 ping_timeouts;
    u32 rtt_min_cyc;
    u32 rtt_med_cyc;
    u32 rtt_p95_cyc;
    u32 rtt_max_cyc;
    u32 atomic_sum;
    u32 atomic_retries_c0;
    u32 atomic_retries_c1;
    u32 atomic_cyc;
    u32 race_sum;
    u32 race_lost;
    u32 race_cyc;
    u32 par_1c_cyc;
    u32 par_2c_cyc;
    u32 par_1c_digest;
    u32 par_2c_digest;
    u32 par_speedup_x1000;
} ebm_smp_suite_t;

/* Deterministic block worker shared between host tests and dual-core silicon benchmark. */
u32 ebm_smp_compute_block(u32 block_id);
u32 ebm_smp_fold_blocks(const u32 *block_crcs, u32 count);

/* Sort helper (in-place ascending Shell sort, zero recursion / zero heap). */
void ebm_u32_sort(u32 *arr, u32 n);

/* Shared Level-1 ASM ISR state symbols shared with the PCNT driver on PRO_CPU. */
extern volatile u32 g_pcnt_irq_fires;
extern volatile u32 g_pcnt_irq_cnt_snap;
extern volatile u32 g_pcnt_irq_status_snap;
extern const unsigned char ebm_smp_pro_vectors[];

/* Execute full dual-core SMP IPC + S32C1I CAS + 1c/2c speedup suite on S3/LX6. */
int ebm_smp_run_suite(ebm_smp_suite_t *out);

#endif
