/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Flash XIP outer orchestration and cache-miss Flash-XIP contention trigger for edma40_zero_discard.
 * In TARGET=flash (HF=1): code resides in .xcode (0x42008xxx) and table in .xconst (0x3c00axxx).
 * In TARGET=ram   (HF=0): compiled into SRAM cleanly without claiming Flash XIP execution. */
#ifndef ZERO_DISCARD_XIP_H
#define ZERO_DISCARD_XIP_H

#include "ebm_types.h"

#define ZERO_DISCARD_XCONST_WORDS 1024u /* 4,096 B = 128 x 32-byte DCache lines */

typedef struct {
    const char *tag;
    u32 trial;
    u32 burst_b;
    u32 sram_f;       /* K descriptors in internal SRAM (0 = PSRAM-only) */
    u32 psram_f;      /* M descriptors in external OPI PSRAM */
    u32 discard_b;    /* programmed sample discard offset (0 = zero programmed discard) */
    u32 quiesce;      /* 1 = Regime B explicit SPI0/EXTMEM quiesce barrier + CPU1 park */
    u32 contend_mode; /* 0=none, 1=CPU0 XIP cache-miss trigger, 2=CPU1 SPI0 PSRAM, 3=CPU1 SPI0 Flash+PSRAM, 4=CPU0 PSRAM */
    u32 contend_us;   /* startup contention duration in microseconds */
    u32 bg_cpu1_pre;  /* 1 = have CPU1 actively hammering SPI0 before Regime B quiesce barrier parks it */
    int expect_err;   /* 1 = fail-closed negative control expecting tot_bad > 0; 2 = cliff expecting lead_bad==0 && tail_bad>0 */
    const char *stream_tag; /* non-NULL => stream first 32 KiB stitched capture as EBM1 */
    int run_seam_neg; /* 1 => run fail-closed 1-sample seam-drop negative control after capture */
} ZeroDiscardCellCfg;

typedef struct {
    u32 (*xip_run_fn)(u32 seed);
    int (*run_cell_fn)(const ZeroDiscardCellCfg *cfg);
} ZeroDiscardXipOps;

extern const u32 zero_discard_xconst_table[ZERO_DISCARD_XCONST_WORDS];

/* Return runtime addresses of XIP functions/table (0x4200xxxx / 0x3c00xxxx in flash mode). */
u32 zero_discard_xip_orch_addr(void);
u32 zero_discard_xip_trig_addr(void);
u32 zero_discard_xip_const_addr(void);

/* Compute deterministic checksum over zero_discard_xconst_table[0..1023] from XIP code. */
u32 zero_discard_xip_const_checksum_ref(void);
u32 zero_discard_xip_call_const_checksum(void);

/* Invoke the Flash-XIP unquiesced capture trigger (raises *vsync_reg = vsync_hi from 0x4200xxxx
 * and forces .xcode + .xconst Flash cache misses for dur_cyc cycles). */
u32 zero_discard_xip_call_trigger(volatile u32 *vsync_reg, u32 vsync_hi, u32 dur_cyc,
                                  u32 *out_elapsed_cyc, u32 *out_lines);

/* Invoke the Flash-XIP outer orchestrator for Regime B (executes loop in 0x4200xxxx,
 * touches .xconst before every trial, calls IRAM capture via ops->run_cell_fn). */
int zero_discard_xip_call_orch_b(const ZeroDiscardXipOps *ops, const ZeroDiscardCellCfg *cfgs, u32 n_cfgs,
                                 u32 *out_xip_crc, u32 *out_const_xor);

#endif
