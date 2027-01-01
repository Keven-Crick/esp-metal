/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 8 MiB OPI PSRAM (APS6408L) 80 MHz DDR bring-up, DCache sync,
 * and mandatory MR8[2:0]=5 (32-byte hybrid burst) warm-reset safe handoff. */
#include "opi_psram.h"

#if !defined(EBM_HOST) && defined(S3)

#define S1(x)   EBM_REG(0x60002000u + (x))
#define S0(x)   EBM_REG(0x60003000u + (x))
#define DC(x)   EBM_REG(0x600c4000u + (x))
#define PAGE(n) EBM_REG(0x600c5000u + 4u * (128u + (n)))
#define IN(s)   EBM_REG(0x60004154u + 4u * (s))
#define PAD(p)  EBM_REG(0x60009004u + 4u * (p))

#define GO       (1u << 18)
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static u32 g_sv_core_clk, g_sv_sram_clk, g_sv_u0, g_sv_u1, g_sv_dc0, g_sv_dc4;
static u32 g_dcache_block;

static int mr_op(u32 addr, u32 *pair, int write, u32 dummy)
{
    S1(0x04u) = addr;
    S1(0x18u) = write ? 0xc8000000u : 0xf0000000u;
    S1(0x1cu) = (31u << 26) | (write ? 0u : dummy - 1u);
    S1(0x20u) = (15u << 28) | (write ? 0xc0c0u : 0x4040u);
    S1(0x58u) = write ? *pair : 0u;
    ebm_memw();
    S1(0u) = GO;
    u32 t = cycles();
    while (S1(0u) & GO) {
        if ((u32)(cycles() - t) >= 240000u) return 0;
    }
    if (!write) *pair = S1(0x58u) & 0xffffu;
    return 1;
}

static int identify(u32 a, u32 b)
{
    /* MR1 vendor AP Memory (0x0D); MR2 KGD=1 and 64 Mbit density (0x83). */
    return (a & 0x1f00u) == 0x0d00u && (b & 0x87u) == 0x83u;
}

static int set_mr(u32 addr, u32 before, u32 mask, u32 bits, u32 dummy)
{
    u32 val = (before & ~mask) | bits;
    if (before != val && !mr_op(addr, &val, 1, dummy)) return 0;
    if (!mr_op(addr, &val, 0, dummy)) return 0;
    return (val & mask) == bits;
}

static int opi_connect(u32 mr8_low3, u32 drive_str,
                       u32 *out_init_4589, u32 *out_set_0123, u32 *out_set_4589)
{
    static const u32 off[] = {4u, 8u, 0x14u, 0x18u, 0x1cu, 0x20u, 0x24u, 0x28u, 0x3cu, 0x58u, 0xa8u, 0xe0u, 0x34u};
    u32 save[COUNT(off)];
    if (S1(0u) || (S1(0x34u) & 0x400u) || (S0(0x34u) & 0x100u)) return 1;
    for (u32 i = 0u; i < COUNT(off); ++i) save[i] = S1(off[i]);
    S1(0x34u) = 1u;
    if ((S1(0x34u) & 3u) != 1u) return 1;
    for (u32 i = 27u; i <= 32u; ++i) PAD(i) = 0xb00u;
    PAD(26u) = 0xd00u;
    for (u32 i = 0u; i < 5u; ++i) {
        PAD(33u + i) = 0x4a00u;
        IN(7u + i) &= ~0x80u;
    }
    static const u32 clocks[] = {0x030103u, 0x050205u, 0x070307u, 0x0b050bu};
    u32 clk = clocks[S0(0xecu) & 3u];
    S0(0x50u) = clk;
    S0(0xdcu) = 0x06000087u;
    S1(0x14u) = clk;
    S1(8u) = 0x002c2270u;
    S1(0x3cu) = 2u;
    S1(0xa8u) = 0u;
    S1(0xe0u) = 0x20000023u;
    S1(0x24u) = 15u;
    S1(0x28u) = 15u;
    delay_us(200u);

    static const u32 counts[] = {8u, 4u, 10u, 6u, 12u, 16u, 18u, 20u};
    int status = 3;
    for (u32 i = 0u; i < COUNT(counts); ++i) {
        u32 d = counts[i], a = 0u, b = 0u, x = 0u, y = 0u;
        if (!mr_op(0u, &a, 0, d) || !mr_op(2u, &b, 0, d)) { status = 2; break; }
        if (!identify(a, b)) continue;
        if (!mr_op(0u, &x, 0, d) || !mr_op(2u, &y, 0, d)) { status = 2; break; }
        if (x != a || y != b) { status = 3; break; }
        if (!safe_temp()) { status = 4; break; }
        if (!mr_op(4u, &x, 0, d) || !mr_op(8u, &y, 0, d)) { status = 2; break; }
        u32 init_4589 = x | (y << 16);
        if (out_init_4589) *out_init_4589 = init_4589;
        field("OPI_PROBE mr0123=", a | (b << 16));
        field(" mr4589=", init_4589);
        text(" dummy="); number(d);
        newline();
        u32 mr0_val = 0x28u | (drive_str & 3u);
        if (!set_mr(0u, a, 0x3fu, mr0_val, d)) { status = 5; break; }
        if (!set_mr(4u, x, 0xe0u, 0x40u, d))   { status = 6; break; }
        if (!set_mr(8u, y, 7u, mr8_low3, d))   { status = 7; break; }
        if (!mr_op(0u, &a, 0, d) || !mr_op(2u, &b, 0, d) ||
            !mr_op(4u, &x, 0, d) || !mr_op(8u, &y, 0, d)) { status = 2; break; }
        u32 set_0123 = a | (b << 16);
        u32 set_4589 = x | (y << 16);
        if (out_set_0123) *out_set_0123 = set_0123;
        if (out_set_4589) *out_set_4589 = set_4589;
        field("OPI_SET mr0123=", set_0123);
        field(" mr4589=", set_4589);
        newline();
        if (!identify(a, b) || (a & 0x3fu) != mr0_val ||
            (x & 0xe0u) != 0x40u || (y & 7u) != mr8_low3) { status = 14; break; }
        status = 0;
        break;
    }
    if (S1(0u) & GO) return 2;
    for (u32 i = 0u; i < COUNT(off); ++i) S1(off[i]) = save[i];
    ebm_memw();
    return status;
}

static int sync_done(void)
{
    u32 t = cycles();
    while ((DC(0x28u) & 15u) != 8u) {
        if ((u32)(cycles() - t) >= 120000000u) return 0;
    }
    return 1;
}

int ebm_opi_dcache_sync(u32 addr, u32 len, u32 cmd)
{
    ebm_memw();
    DC(0x2cu) = addr;
    DC(0x30u) = len >> (4u + g_dcache_block);
    DC(0x28u) = cmd;
    ebm_memw();
    return sync_done();
}

int ebm_opi_map_80mhz(u32 *out_init_mr4589)
{
    g_sv_dc0 = DC(0u);
    g_sv_dc4 = DC(4u);
    g_sv_core_clk = S0(0xecu);
    g_sv_sram_clk = S0(0x50u);
    g_sv_u0 = EBM_REG(0x600c1004u);
    g_sv_u1 = EBM_REG(0x600c1014u);

    EBM_REG(0x600c0048u) |= 5u;
    DC(0x12cu) = 5u;
    DC(0x148u) = 0x00ffffffu;
    DC(8u) |= 5u;

    /* Safely transition DCache to 32-byte blocksize (block=1) whether starting from RAM or Flash boot. */
    if (g_sv_dc0 & 1u) {
        g_dcache_block = (g_sv_dc0 >> 3) & 3u;
        DC(0u) &= ~1u;
        DC(4u) |= 1u;
        ebm_memw();
    } else {
        /* RAM download mode: allocate 32 KiB SRAM2 to DCache data array. */
        EBM_REG(0x600c1014u) &= ~EBM_BIT(3);
        EBM_REG(0x600c1004u) = (EBM_REG(0x600c1004u) & ~0xf0u) | 0x20u;
    }
    DC(0u) = (DC(0u) & ~(7u << 2)) | (1u << 3);
    g_dcache_block = 1u;

    int st = opi_connect(5u, 0u, out_init_mr4589, NULL, NULL);
    if (st) {
        line("opi_conn_fail", (u32)st);
        return 0;
    }

    /* Step 1: 20 MHz DDR verify. */
    S0(0x3cu) |= EBM_BIT(0);
    S0(0x34u) &= ~EBM_BIT(1);
    S0(0xbcu) = 0u;
    S0(0xc0u) = 0u;
    S0(0xc4u) = 0u;
    S0(0xe4u) = 0x3021u;
    S0(0x44u) = 15u << 18;
    S0(0x48u) = 0xf0000000u;
    S0(0x4cu) = 0xf0008080u;
    S0(0x40u) = (7u << 22) | (3u << 20) | (31u << 14) | (17u << 6) | 0x39u;

    for (u32 i = 0u; i < 128u; ++i) PAGE(i) = 0x8000u | i;
    ebm_memw();
    for (u32 i = 0u; i < 128u; ++i) {
        if ((PAGE(i) & 0xffffu) != (0x8000u | i)) return 0;
    }
    DC(4u) &= ~1u;
    DC(0u) |= 1u;
    ebm_memw();
    if ((DC(0x28u) & 7u) && !sync_done()) return 0;
    if (!ebm_opi_dcache_sync(EBM_OPI_BASE, EBM_OPI_LEN, EBM_DCACHE_INVALIDATE)) return 0;

    u32 probe_addr = EBM_OPI_BASE + 0x10000u;
    volatile u32 *p = (volatile u32 *)(uptr)probe_addr;
    for (u32 i = 0u; i < 1024u; ++i) p[i] = 0xa5a50000u ^ i;
    if (!ebm_opi_dcache_sync(probe_addr, 4096u, EBM_DCACHE_WRITEBACK) ||
        !ebm_opi_dcache_sync(probe_addr, 4096u, EBM_DCACHE_INVALIDATE)) return 0;
    for (u32 i = 0u; i < 1024u; ++i) {
        if (p[i] != (0xa5a50000u ^ i)) return 0;
    }

    /* Step 2: 80 MHz DDR (160 MHz core / 2) with 160M/80M DTR tuning {din_mode=4, din_num=0, extra_dummy=2}. */
    ebm_opi_dcache_sync(EBM_OPI_BASE, EBM_OPI_LEN, EBM_DCACHE_INVALIDATE);
    S0(0xecu) = (S0(0xecu) & ~3u) | 2u;
    S0(0x50u) = 0x00010001u;
    S0(0x3fcu) |= EBM_BIT(30) | (3u << 28);
    S0(0xe4u) = 0x3023u;
    S0(0xbcu) = EBM_BIT(0) | EBM_BIT(1) | (2u << 2);
    S0(0xc0u) = 4u * 0x01249249u;
    S0(0xc4u) = 0u;
    ebm_memw();

    u32 seed = 0x5a6b7c8du, s = seed, nwords = (256u * 1024u) / 4u;
    for (u32 i = 0u; i < nwords; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        p[i] = s;
    }
    if (!ebm_opi_dcache_sync(probe_addr, 256u * 1024u, EBM_DCACHE_WRITEBACK) ||
        !ebm_opi_dcache_sync(probe_addr, 256u * 1024u, EBM_DCACHE_INVALIDATE)) return 0;
    s = seed;
    u32 bad = 0u;
    for (u32 i = 0u; i < nwords; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        if (p[i] != s) bad++;
    }
    field("OPI_80M_PRBS bad=", bad);
    field(" s0_clk=", S0(0x50u));
    field(" s0_core=", S0(0xecu));
    field(" s0_ddr=", S0(0xe4u));
    field(" s0_tc=", S0(0xbcu));
    newline();
    return bad == 0u;
}

int ebm_opi_safe_handoff(u32 *out_final_mr0123, u32 *out_final_mr4589)
{
    ebm_memw();
    ebm_opi_dcache_sync(EBM_OPI_BASE, EBM_OPI_LEN, EBM_DCACHE_INVALIDATE);
    DC(0u) &= ~1u;
    DC(4u) |= 1u;
    ebm_memw();
    S0(0xbcu) = 0u;
    S0(0xc0u) = 0u;
    S0(0xc4u) = 0u;
    S0(0xecu) = g_sv_core_clk;
    S0(0x50u) = g_sv_sram_clk;
    EBM_REG(0x600c1004u) = g_sv_u0;
    EBM_REG(0x600c1014u) = g_sv_u1;
    DC(0u) = g_sv_dc0;
    DC(4u) = g_sv_dc4;
    ebm_memw();

    u32 final_0123 = 0u, final_4589 = 0u;
    int st = opi_connect(5u, 1u, NULL, &final_0123, &final_4589);
    if (out_final_mr0123) *out_final_mr0123 = final_0123;
    if (out_final_mr4589) *out_final_mr4589 = final_4589;
    line("final_mr0123", final_0123);
    line("final_mr4589", final_4589);
    line("opi_handoff_ok", (u32)(st == 0));
    return st == 0;
}

#else

int ebm_opi_map_80mhz(u32 *out_init_mr4589)
{
    if (out_init_mr4589) *out_init_mr4589 = 0u;
    return 0;
}

int ebm_opi_dcache_sync(u32 addr, u32 len, u32 cmd)
{
    (void)addr; (void)len; (void)cmd;
    return 0;
}

int ebm_opi_safe_handoff(u32 *out_final_mr0123, u32 *out_final_mr4589)
{
    if (out_final_mr0123) *out_final_mr0123 = 0u;
    if (out_final_mr4589) *out_final_mr4589 = 0u;
    return 0;
}

#endif
