/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK ESP32-S3 40 MHz x8 Direct-EDMA OPI PSRAM startup-transient cure.
 * Uses the shared drivers/opi_psram.c 80 MHz DDR mapper and MR8[2:0]=5 safe handoff.
 * Internal LEDC loopback proves internal timing/DMA integrity only (not external pad timing). */
#include "sci_common.h"
#include "opi_psram.h"

#ifdef S3
#define SYS(x)  REG(0x600c0000u + (x))
#define LED(x)  REG(0x60019000u + (x))
#define CAM(x)  REG(0x60041000u + (x))
#define DMA(x)  REG(0x6003f000u + (x))
#define IN(s)   REG(0x60004154u + 4u * (s))
#define OUT(p)  REG(0x60004554u + 4u * (p))
#define PAD(p)  REG(0x60009004u + 4u * (p))

#define DISCARD_BASE (EBM_OPI_BASE + 0x000000u)
#define CAP_BASE     (EBM_OPI_BASE + 0x010000u)
#define TAIL_BASE    (EBM_OPI_BASE + 0x420000u)
#define CONTEND_BASE (EBM_OPI_BASE + 0x500000u)

#define LO    0xbcu
#define HI    0xb8u
#define CHUNK 2048u

static void edma_stim_init(void)
{
    SYS(0x18u) |= BIT(11);
    SYS(0x1cu) |= BIT(6) | BIT(8);
    SYS(0x20u) |= BIT(11);
    SYS(0x24u) |= BIT(6) | BIT(8);
    SYS(0x20u) &= ~BIT(11);
    SYS(0x24u) &= ~(BIT(6) | BIT(8));
    DMA(0x3c8u) |= BIT(4);

    static const u32 pins[4] = {18u, 38u, 39u, 40u};
    PAD(17u) = BIT(12) | (3u << 10) | BIT(9);
    OUT(17u) = BIT(10) | 149u;
    REG(0x60004024u) = BIT(17);
    IN(149u) = BIT(7) | 17u;
    IN(150u) = HI; IN(151u) = HI; IN(152u) = HI;

    for (u32 i = 0u; i < 4u; ++i) {
        u32 pin = pins[i];
        PAD(pin) = BIT(12) | (2u << 10) | BIT(9);
        OUT(pin) = BIT(10) | (73u + i);
        if (pin < 32u) REG(0x60004024u) = BIT(pin);
        else           REG(0x60004030u) = BIT(pin - 32u);
        IN(133u + i) = BIT(7) | pin;
    }
    IN(133u + 4u) = LO; IN(133u + 5u) = LO;
    IN(133u + 6u) = HI; IN(133u + 7u) = LO;

    static const u32 divs[4] = {2560u, 1280u, 5120u, 10240u};
    LED(0xd0u) = BIT(31) | 3u;
    for (u32 i = 0u; i < 4u; ++i) {
        u32 toff = 0xa0u + 8u * i, coff = 0x14u * i;
        LED(toff) = BIT(25) | (divs[i] << 4) | 2u;
        LED(coff + 4u) = 0u;
        LED(coff + 8u) = 2u << 4;
        LED(coff + 12u) = BIT(31) | BIT(30) | BIT(20) | BIT(10);
        LED(coff + 0u) = BIT(4) | BIT(2) | i;
    }
    delay_us(200u);
}

typedef struct {
    u32 guard_bad, edges[4], bad[4], min_w[4], max_w[4];
    u32 first_bad, last_bad, hist_short, hist_long;
} EdmaAudit;

static void edma_audit(const u8 *buf, u32 nbytes, EdmaAudit *a)
{
    static const u32 exp_w[4] = {20u, 10u, 40u, 80u};
    a->guard_bad = 0u; a->first_bad = 0xffffffffu; a->last_bad = 0u;
    a->hist_short = 0u; a->hist_long = 0u;
    u32 prev_edge[4], seen[4];
    u8 b0 = buf[0];
    for (u32 l = 0u; l < 4u; ++l) {
        a->edges[l] = 0u; a->bad[l] = 0u;
        a->min_w[l] = 0xffffffffu; a->max_w[l] = 0u;
        prev_edge[l] = 0u; seen[l] = 0u;
    }
    if ((b0 >> 6) != 1u) a->guard_bad++;
    for (u32 i = 1u; i < nbytes; ++i) {
        u8 v = buf[i];
        if ((v >> 6) != 1u) a->guard_bad++;
        u8 chg = (u8)(v ^ b0);
        b0 = v;
        if (!chg) continue;
        for (u32 l = 0u; l < 4u; ++l) {
            if (chg & (1u << l)) {
                a->edges[l]++;
                if (seen[l]) {
                    u32 w = i - prev_edge[l];
                    if (w < a->min_w[l]) a->min_w[l] = w;
                    if (w > a->max_w[l]) a->max_w[l] = w;
                    if (w != exp_w[l]) {
                        a->bad[l]++;
                        if (prev_edge[l] < a->first_bad) a->first_bad = prev_edge[l];
                        if (prev_edge[l] > a->last_bad)  a->last_bad  = prev_edge[l];
                        if (w < exp_w[l]) a->hist_short++; else a->hist_long++;
                    }
                }
                prev_edge[l] = i;
                seen[l] = 1u;
            }
        }
    }
}

static int edma_cell(const char *tag, u32 trial, u32 burst_b, u32 nframes, u32 mode_flags, int expect_err)
{
    if (!safe_temp()) halt();
    EbmDesc *desc = sci_arena.edma.desc;
    u32 bk_code = (burst_b == 64u) ? 2u : 1u;
    u32 discard_f = (mode_flags & 4u) ? EDMA_DISCARD_F : 0u;
    u32 total_f = discard_f + nframes;
    u32 chain_f = total_f + EDMA_SPARE_F;
    u32 cap_bytes = nframes * CHUNK;

    volatile u32 *wp;
    if (discard_f) {
        wp = (volatile u32 *)DISCARD_BASE;
        for (u32 i = 0u; i < (discard_f * CHUNK) / 4u; ++i) wp[i] = 0x80808080u;
        ebm_opi_dcache_sync(DISCARD_BASE, discard_f * CHUNK, EBM_DCACHE_WRITEBACK);
        ebm_opi_dcache_sync(DISCARD_BASE, discard_f * CHUNK, EBM_DCACHE_INVALIDATE);
    }
    wp = (volatile u32 *)CAP_BASE;
    for (u32 i = 0u; i < cap_bytes / 4u; ++i) wp[i] = 0x80808080u;
    ebm_opi_dcache_sync(CAP_BASE, cap_bytes, EBM_DCACHE_WRITEBACK);
    ebm_opi_dcache_sync(CAP_BASE, cap_bytes, EBM_DCACHE_INVALIDATE);
    ebm_opi_dcache_sync(TAIL_BASE, EDMA_SPARE_F * CHUNK, EBM_DCACHE_INVALIDATE);
    if (mode_flags & 2u) ebm_opi_dcache_sync(CONTEND_BASE, 262144u, EBM_DCACHE_INVALIDATE);

    for (u32 i = 0u; i < chain_f; ++i) {
        u32 addr = (i < discard_f) ? (DISCARD_BASE + i * CHUNK) :
                   (i < total_f)   ? (CAP_BASE + (i - discard_f) * CHUNK) :
                                     (TAIL_BASE + (i - total_f) * CHUNK);
        desc[i].buffer = addr;
        desc[i].next   = (i + 1u == chain_f) ? 0u : (u32)(uptr)&desc[i + 1u];
        desc[i].status = BIT(31) | CHUNK;
    }
    mem_barrier();

    DMA(0u) = 13u; DMA(0u) = 12u;
    DMA(4u) = BIT(12) | (bk_code << 13) | 12u;
    DMA(0x48u) = 5u;
    DMA(0x14u) = 0x3ffu;

    CAM(8u) = 0u;
    CAM(4u) = (3u << 29) | (4u << 9); /* 40 MHz */
    CAM(8u) = CHUNK - 1u;
    CAM(12u) = 0u;
    CAM(4u) |= BIT(4);

    if (mode_flags & 1u) {
        delay_us(120u);
        IN(152u) = LO;
        CAM(8u) |= BIT(30); CAM(8u) &= ~BIT(30);
        CAM(8u) |= BIT(31); CAM(8u) &= ~BIT(31);
        DMA(0x14u) = 0x3ffu;
        DMA(0x20u) = ((u32)(uptr)desc & 0xfffffu) | BIT(22);
        CAM(4u) |= BIT(4);
        CAM(8u) |= BIT(29);
        delay_us(5u);
    } else {
        CAM(8u) |= BIT(30); CAM(8u) &= ~BIT(30);
        CAM(8u) |= BIT(31); CAM(8u) &= ~BIT(31);
        DMA(0x14u) = 0x3ffu;
        DMA(0x20u) = ((u32)(uptr)desc & 0xfffffu) | BIT(22);
        IN(152u) = LO;
        CAM(4u) |= BIT(4);
        CAM(8u) |= BIT(29);
        delay_us(2u);
    }

    u32 t0 = cycles(), flags = 0u;
    IN(152u) = HI;
    if (mode_flags & 2u) {
        volatile const u32 *cp = (volatile const u32 *)CONTEND_BASE;
        u32 sink = 0u;
        for (u32 k = 0u; k < 160u; ++k) sink ^= cp[(k * 16u) & 0xffffu];
        (void)sink;
    }

    u32 timeout_cyc = (nframes * 20u + 200000u) * 240u;
    while (desc[total_f - 1u].status & BIT(31)) {
        flags |= DMA(8u);
        if ((flags & 0x3dcu) || ((u32)(cycles() - t0) > timeout_cyc)) break;
    }
    u32 elapsed = cycles() - t0;
    CAM(8u) &= ~BIT(29); CAM(4u) |= BIT(4);
    DMA(0x20u) |= BIT(21);
    flags |= DMA(8u);
    mem_barrier();

    u32 bad_desc = 0u;
    for (u32 i = 0u; i < total_f; ++i) {
        if ((desc[i].status & 0xd0ffffffu) != (BIT(30) | (CHUNK << 12) | CHUNK)) bad_desc++;
    }

    if (discard_f) ebm_opi_dcache_sync(DISCARD_BASE, discard_f * CHUNK, EBM_DCACHE_INVALIDATE);
    ebm_opi_dcache_sync(CAP_BASE, cap_bytes, EBM_DCACHE_INVALIDATE);

    EdmaAudit pre_a, main_a;
    u32 pre_bad = 0u;
    if (discard_f) {
        edma_audit((const u8 *)DISCARD_BASE, discard_f * CHUNK, &pre_a);
        pre_bad = pre_a.bad[0] + pre_a.bad[1] + pre_a.bad[2] + pre_a.bad[3];
    }
    edma_audit((const u8 *)CAP_BASE, cap_bytes, &main_a);
    u32 tot_bad = main_a.bad[0] + main_a.bad[1] + main_a.bad[2] + main_a.bad[3];
    int ok = (bad_desc == 0u) && (main_a.guard_bad == 0u) &&
             (expect_err ? (tot_bad > 0u) : (tot_bad == 0u));

    text("EDMA tag="); text(tag);
    dec_field(" tr=", trial); dec_field(" B=", burst_b);
    dec_field(" nf=", nframes); dec_field(" disc=", discard_f * CHUNK);
    dec_field(" cyc=", elapsed); field(" raw=", flags);
    dec_field(" bdesc=", bad_desc); dec_field(" grd=", main_a.guard_bad);
    dec_field(" pre_err=", pre_bad); dec_field(" err=", tot_bad);
    dec_field(" w0min=", main_a.min_w[0]); dec_field(" w0max=", main_a.max_w[0]);
    dec_field(" w1min=", main_a.min_w[1]); dec_field(" w1max=", main_a.max_w[1]);
    if (tot_bad) { dec_field(" first=", main_a.first_bad); dec_field(" last=", main_a.last_bad); }
    dec_field(" ok=", (u32)ok); dec_field(" temp=", temperature());
    newline();
    return ok;
}

int edma40_run(int full_matrix)
{
    if (!ebm_opi_map_80mhz(NULL)) {
        (void)ebm_opi_safe_handoff(NULL, NULL);
        line("edma40_ok", 0u);
        return 0;
    }
    edma_stim_init();
    int ok = 1;
    ok &= edma_cell("CTRL_SPI0_BURST_B32", 0u, 32u, 512u, 2u, 1);
    ok &= edma_cell("TREAT_BURST_DISC_B32", 0u, 32u, 512u, 1u | 2u | 4u, 0);
    u32 n_tr = full_matrix ? 5u : 1u;
    for (u32 tr = 0u; tr < n_tr; ++tr) ok &= edma_cell("TREAT_B32_1M", tr, 32u, 512u,  1u | 4u, 0);
    for (u32 tr = 0u; tr < n_tr; ++tr) ok &= edma_cell("TREAT_B32_4M", tr, 32u, 2048u, 1u | 4u, 0);
    for (u32 tr = 0u; tr < n_tr; ++tr) ok &= edma_cell("TREAT_B64_1M", tr, 64u, 512u,  1u | 4u, 0);
    for (u32 tr = 0u; tr < n_tr; ++tr) ok &= edma_cell("TREAT_B64_4M", tr, 64u, 2048u, 1u | 4u, 0);

    ok &= ebm_opi_safe_handoff(NULL, NULL);
    line("edma40_ok", (u32)ok);
    return ok;
}
#endif
