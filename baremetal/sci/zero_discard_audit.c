/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Portable C99 stitched SRAM+PSRAM 40 MHz x8 waveform auditor with exact seam verification. */
#include "zero_discard_audit.h"

static inline void audit_step(u8 v, u32 idx, u32 seam,
                              u8 *b0, u32 prev_edge[4], u32 seen[4],
                              ZeroDiscardAudit *a)
{
    static const u32 exp_w[4] = {20u, 10u, 40u, 80u};
    if ((v >> 6) != 1u) a->guard_bad++;
    u8 chg = (u8)(v ^ *b0);
    *b0 = v;
    if (!chg) return;
    for (u32 l = 0u; l < 4u; ++l) {
        if (chg & (1u << l)) {
            a->edges[l]++;
            if (seen[l]) {
                u32 pe = prev_edge[l];
                u32 w = idx - pe;
                if (w < a->min_w[l]) a->min_w[l] = w;
                if (w > a->max_w[l]) a->max_w[l] = w;
                int touches_seam = (seam != 0u) && (pe <= seam) && (idx >= seam);
                if (touches_seam) {
                    a->seam_edges++;
                    if (a->seam_w[l] == 0u || w != exp_w[l]) a->seam_w[l] = w;
                }
                if (w != exp_w[l]) {
                    a->bad[l]++;
                    if (pe < a->first_bad) a->first_bad = pe;
                    if (pe > a->last_bad)  a->last_bad  = pe;
                    if (w < exp_w[l]) a->hist_short++;
                    else              a->hist_long++;
                    if (touches_seam) {
                        a->seam_bad++;
                    } else if (seam != 0u && idx < seam) {
                        a->lead_bad++;
                    } else {
                        a->tail_bad++;
                    }
                }
            }
            prev_edge[l] = idx;
            seen[l] = 1u;
        }
    }
}

void zero_discard_audit_stitched(const u8 *seg0, u32 len0,
                                 const u8 *seg1, u32 len1,
                                 u32 skip_bytes, ZeroDiscardAudit *a)
{
    u32 prev_edge[4], seen[4];
    a->guard_bad  = 0u;
    a->first_bad  = 0xffffffffu;
    a->last_bad   = 0u;
    a->hist_short = 0u;
    a->hist_long  = 0u;
    a->lead_bad   = 0u;
    a->seam_bad   = 0u;
    a->seam_edges = 0u;
    a->tail_bad   = 0u;
    for (u32 l = 0u; l < 4u; ++l) {
        a->edges[l]  = 0u;
        a->bad[l]    = 0u;
        a->min_w[l]  = 0xffffffffu;
        a->max_w[l]  = 0u;
        a->seam_w[l] = 0u;
        prev_edge[l] = 0u;
        seen[l]      = 0u;
    }

    u32 total = len0 + len1;
    if (skip_bytes >= total || total == 0u) return;

    u32 seam = (len0 > 0u && len1 > 0u) ? len0 : 0u;
    u32 i = skip_bytes;
    u8 b0 = (i < len0) ? seg0[i] : seg1[i - len0];
    if ((b0 >> 6) != 1u) a->guard_bad++;
    i++;

    /* Segment 0 (Internal SRAM lead-in, if any) */
    if (seg0 && i < len0) {
        for (; i < len0; ++i) {
            audit_step(seg0[i], i, seam, &b0, prev_edge, seen, a);
        }
    }

    /* Segment 1 (External OPI PSRAM tail, if any) */
    if (seg1 && i < total) {
        u32 j = i - len0;
        for (; j < len1; ++j, ++i) {
            audit_step(seg1[j], i, seam, &b0, prev_edge, seen, a);
        }
    }
}
