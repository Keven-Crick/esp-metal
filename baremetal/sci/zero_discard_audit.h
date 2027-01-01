/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Portable C99 stitched SRAM+PSRAM 40 MHz x8 waveform auditor with exact seam verification. */
#ifndef ZERO_DISCARD_AUDIT_H
#define ZERO_DISCARD_AUDIT_H

#include "ebm_types.h"

typedef struct {
    u32 guard_bad;
    u32 edges[4];
    u32 bad[4];
    u32 min_w[4];
    u32 max_w[4];
    u32 first_bad;
    u32 last_bad;
    u32 hist_short;
    u32 hist_long;
    u32 lead_bad;     /* malformed pulse starting strictly inside seg0 ([0..len0-1]) */
    u32 seam_bad;     /* malformed pulse straddling exact seam (prev_edge < len0 && cur_edge >= len0) */
    u32 seam_edges;   /* count of interior pulses straddling exact seam across all 4 lanes */
    u32 tail_bad;     /* malformed pulse starting strictly inside seg1 (prev_edge >= len0) */
    u32 seam_w[4];    /* exact measured pulse width straddling the seam on lane 0..3 (0 if none) */
} ZeroDiscardAudit;

/* Audit contiguous waveform formed by seg0[0..len0-1] immediately followed by seg1[0..len1-1],
 * skipping the first skip_bytes samples (0 for zero programmed GDMA discard: guard bits checked
 * from byte 0 and interior pulse widths checked after each lane's first observed transition).
 * Expected interior half-period widths at 40 MHz: D0=20 (1 MHz), D1=10 (2 MHz),
 * D2=40 (500 kHz), D3=80 (250 kHz); guard bits D7:D6 == 01 (byte >> 6 == 1). */
void zero_discard_audit_stitched(const u8 *seg0, u32 len0,
                                 const u8 *seg1, u32 len1,
                                 u32 skip_bytes, ZeroDiscardAudit *a);

static inline u32 zero_discard_audit_tot_bad(const ZeroDiscardAudit *a)
{
    return a->bad[0] + a->bad[1] + a->bad[2] + a->bad[3];
}

#endif
