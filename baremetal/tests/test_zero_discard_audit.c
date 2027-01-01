/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host C99 + ASan/UBSan test suite for stitched SRAM->PSRAM 40 MHz waveform auditor,
 * exact seam verification, fail-closed 1-sample seam-drop/dup controls, and discard sweep. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "zero_discard_audit.h"

static void gen_ideal_wave(u8 *buf, u32 n, u32 phase_off)
{
    /* Guard D7:D6 = 01 (0x40), D0 half-period 20, D1=10, D2=40, D3=80. */
    for (u32 i = 0u; i < n; ++i) {
        u32 t = i + phase_off;
        u8 v = 0x40u;
        if ((t / 20u) & 1u) v |= 1u << 0;
        if ((t / 10u) & 1u) v |= 1u << 1;
        if ((t / 40u) & 1u) v |= 1u << 2;
        if ((t / 80u) & 1u) v |= 1u << 3;
        buf[i] = v;
    }
}

static void fail(const char *msg)
{
    fprintf(stderr, "HOST TEST FAIL: %s\n", msg);
    exit(1);
}

int main(void)
{
    const u32 LEAD = 16384u;
    const u32 TAIL = 32768u;
    const u32 TOT  = LEAD + TAIL;
    u8 *full = (u8 *)malloc(TOT);
    u8 *seg0 = (u8 *)malloc(LEAD);
    u8 *seg1 = (u8 *)malloc(TAIL);
    if (!full || !seg0 || !seg1) fail("oom");

    /* 1. Ideal stitched SRAM->PSRAM waveform across non-zero phase offsets (tests boundary edge cases!). */
    for (u32 ph = 0u; ph < 80u; ++ph) {
        gen_ideal_wave(full, TOT, ph);
        memcpy(seg0, full, LEAD);
        memcpy(seg1, full + LEAD, TAIL);
        ZeroDiscardAudit a;
        zero_discard_audit_stitched(seg0, LEAD, seg1, TAIL, 0u, &a);
        if (a.guard_bad != 0u || zero_discard_audit_tot_bad(&a) != 0u ||
            a.lead_bad != 0u || a.seam_bad != 0u || a.tail_bad != 0u ||
            a.seam_edges < 4u ||
            a.seam_w[0] != 20u || a.seam_w[1] != 10u || a.seam_w[2] != 40u || a.seam_w[3] != 80u) {
            fprintf(stderr, "ph=%u sedg=%u sw=%u,%u,%u,%u err=%u\n",
                    ph, a.seam_edges, a.seam_w[0], a.seam_w[1], a.seam_w[2], a.seam_w[3],
                    zero_discard_audit_tot_bad(&a));
            fail("ideal stitched audit failed");
        }

        /* 2. Fail-closed 1-sample seam-drop negative control: MUST catch all 4 lanes at seam! */
        ZeroDiscardAudit neg_drop;
        zero_discard_audit_stitched(seg0, LEAD - 1u, seg1, TAIL, 0u, &neg_drop);
        if (neg_drop.seam_bad != 4u || neg_drop.seam_w[0] != 19u || neg_drop.seam_w[1] != 9u ||
            neg_drop.seam_w[2] != 39u || neg_drop.seam_w[3] != 79u || neg_drop.hist_short != 4u) {
            fail("1-sample seam-drop negative control missed");
        }
    }

    /* 3. Fail-closed 1-sample seam-duplication negative control. */
    gen_ideal_wave(full, TOT, 7u);
    memcpy(seg0, full, LEAD);
    u8 *seg1_dup = (u8 *)malloc(TAIL + 1u);
    if (!seg1_dup) fail("oom");
    seg1_dup[0] = seg0[LEAD - 1u];
    memcpy(seg1_dup + 1u, full + LEAD, TAIL);
    ZeroDiscardAudit neg_dup;
    zero_discard_audit_stitched(seg0, LEAD, seg1_dup, TAIL + 1u, 0u, &neg_dup);
    if (neg_dup.seam_bad != 4u || neg_dup.seam_w[0] != 21u || neg_dup.seam_w[1] != 11u ||
        neg_dup.seam_w[2] != 41u || neg_dup.seam_w[3] != 81u || neg_dup.hist_long != 4u) {
        fail("1-sample seam-dup negative control missed");
    }
    free(seg1_dup);

    /* 4. Guard-bit poison detection (0x80 at sample 0 and at seam). */
    gen_ideal_wave(full, TOT, 3u);
    memcpy(seg0, full, LEAD);
    memcpy(seg1, full + LEAD, TAIL);
    seg0[0] = 0x80u;
    seg1[0] = 0x80u;
    ZeroDiscardAudit g;
    zero_discard_audit_stitched(seg0, LEAD, seg1, TAIL, 0u, &g);
    if (g.guard_bad != 2u) fail("guard-bit poison detection failed");

    /* 5. Startup-transient discard sweep (plant 5-sample drop at idx=1500, verify d<=1024 catches, d>=2048 clears). */
    gen_ideal_wave(full, TOT, 5u);
    memmove(full + 1500u, full + 1505u, TOT - 1505u);
    static const u32 ds[7] = {0u, 64u, 256u, 1024u, 2048u, 4096u, 8192u};
    for (u32 k = 0u; k < 7u; ++k) {
        ZeroDiscardAudit da;
        zero_discard_audit_stitched(NULL, 0u, full, TOT - 5u, ds[k], &da);
        u32 tb = zero_discard_audit_tot_bad(&da);
        if (ds[k] <= 1024u && tb == 0u) fail("discard sweep missed planted startup drop");
        if (ds[k] >= 2048u && tb != 0u) fail("discard sweep false positive after drop");
    }

    /* 6. Honest physical cliff test: clean SRAM lead-in, planted drop strictly inside PSRAM tail. */
    gen_ideal_wave(full, TOT, 11u);
    memcpy(seg0, full, LEAD);
    memcpy(seg1, full + LEAD, TAIL);
    memmove(seg1 + 500u, seg1 + 503u, TAIL - 503u);
    ZeroDiscardAudit cl;
    zero_discard_audit_stitched(seg0, LEAD, seg1, TAIL - 3u, 0u, &cl);
    if (cl.lead_bad != 0u || cl.seam_bad != 0u || cl.tail_bad != 4u || cl.first_bad < LEAD) {
        fail("cliff localization failed");
    }

    free(full); free(seg0); free(seg1);
    printf("ZERO DISCARD AUDIT PASS (80 phases + seam-drop + seam-dup + guard + discard-sweep + cliff)\n");
    return 0;
}
