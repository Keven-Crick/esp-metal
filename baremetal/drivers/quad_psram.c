/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK ESP32-S3R2 2 MiB Quad SPI PSRAM (AP Memory APS1604M / ESP-PSRAM16H)
 * bring-up on MSPI CS1 (GPIO26), full 2 MiB QPI DCache MMU verification, and clean 0xF5 handoff.
 * Leaves GPIO33..37 strictly untouched (used for Vext/LED/ADC/GNSS on Heltec V4.3). */
#include "quad_psram.h"
#include "ebm_telemetry.h"

u32 ebm_quad_psram_decode_size(u32 id_word0)
{
    u32 mfid = id_word0 & 0xffu;
    u32 kgd  = (id_word0 >> 8) & 0xffu;
    if (mfid != 0x0du || kgd != 0x5du) return 0u;
    u32 eid47_40 = (id_word0 >> 16) & 0xffu;
    if (eid47_40 == 0x26u) return 8u * 1024u * 1024u;
    u32 density = (eid47_40 >> 5) & 0x07u;
    if (density == 0u) return 2u * 1024u * 1024u;
    if (density == 1u) return 4u * 1024u * 1024u;
    if (density == 2u) return 8u * 1024u * 1024u;
    return 0u;
}

#if !defined(EBM_HOST) && defined(S3)

#define S1(x)   EBM_REG(0x60002000u + (x))
#define S0(x)   EBM_REG(0x60003000u + (x))
#define DC(x)   EBM_REG(0x600c4000u + (x))
#define PAGE(n) EBM_REG(0x600c5000u + 4u * (128u + (n)))
#define PAD(p)  EBM_REG(0x60009004u + 4u * (p))
#define GO      (1u << 18)
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static u32 g_qp_block;

static int s1_cmd(u8 cmd, int qpi_cmd, u32 addr, u32 addr_bits,
                  u32 dummy_cyc, const u32 *tx_w, u32 tx_bits,
                  u32 *rx_w, u32 rx_bits)
{
    /* 1-wire SPI or QPI command phase on SPI1 CS1 */
    u32 ctrl = 0x002c0000u | (qpi_cmd ? EBM_BIT(8) : 0u);
    u32 user = EBM_BIT(31); /* USR_COMMAND */
    u32 user1 = 0u;
    if (addr_bits > 0u) {
        user |= EBM_BIT(30);
        user1 |= ((addr_bits - 1u) & 0x3fu) << 26;
        S1(0x04u) = addr << (32u - addr_bits);
    } else {
        S1(0x04u) = 0u;
    }
    if (dummy_cyc > 0u) {
        user |= EBM_BIT(29);
        user1 |= (dummy_cyc - 1u) & 0x3fu;
    }
    if (tx_bits > 0u) {
        user |= EBM_BIT(27);
        S1(0x24u) = tx_bits - 1u;
        u32 nw = (tx_bits + 31u) / 32u;
        for (u32 i = 0u; i < nw; ++i) S1(0x58u + 4u * i) = tx_w[i];
    }
    if (rx_bits > 0u) {
        user |= EBM_BIT(28);
        S1(0x28u) = rx_bits - 1u;
        S1(0x58u) = 0u;
        S1(0x5cu) = 0u;
    }
    S1(0x08u) = ctrl;
    S1(0x18u) = user;
    S1(0x1cu) = user1;
    S1(0x20u) = (7u << 28) | (u32)cmd;
    ebm_memw();
    S1(0x00u) = GO;
    u32 t = cycles();
    while (S1(0x00u) & GO) {
        if ((u32)(cycles() - t) >= 240000u) return 0;
    }
    if (rx_bits > 0u && rx_w) {
        u32 nw = (rx_bits + 31u) / 32u;
        for (u32 i = 0u; i < nw; ++i) rx_w[i] = S1(0x58u + 4u * i);
    }
    return 1;
}

static int dc_sync_done(void)
{
    u32 t = cycles();
    while ((DC(0x28u) & 15u) != 8u) {
        if ((u32)(cycles() - t) >= 120000000u) return 0;
    }
    return 1;
}

static int dc_sync(u32 addr, u32 len, u32 cmd)
{
    ebm_memw();
    DC(0x2cu) = addr;
    DC(0x30u) = len >> (4u + g_qp_block);
    DC(0x28u) = cmd;
    ebm_memw();
    return dc_sync_done();
}

static inline u32 qp_next(u32 x)
{
    x ^= x << 13;
    x ^= x >> 17;
    return x ^ (x << 5);
}

static int s1_exit_qpi_only(void)
{
    static const u32 off[] = {4u, 8u, 0x14u, 0x18u, 0x1cu, 0x20u, 0x24u, 0x28u, 0x3cu, 0x58u, 0x5cu, 0xa8u, 0xe0u, 0x34u};
    u32 save[COUNT(off)];
    if (S1(0u)) return 0;
    for (u32 i = 0u; i < COUNT(off); ++i) save[i] = S1(off[i]);
    S1(0x34u) = 1u; /* CS0 off, CS1 on */
    static const u32 clocks[] = {0x030103u, 0x050205u, 0x070307u, 0x0b050bu};
    S1(0x14u) = clocks[S0(0xecu) & 3u];
    S1(0xe0u) = 0u;
    int ok = s1_cmd(0xF5u, 1, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    ok = ok && s1_cmd(0x66u, 0, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    ok = ok && s1_cmd(0x99u, 0, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    delay_us(100u);
    for (u32 i = 0u; i < COUNT(off); ++i) S1(off[i]) = save[i];
    ebm_memw();
    return ok;
}

int ebm_quad_psram_test(ebm_quad_psram_res_t *res)
{
    if (!res) return 0;
    u8 *zp = (u8 *)res;
    for (u32 i = 0u; i < sizeof(*res); ++i) zp[i] = 0u;
    if (!safe_temp()) { res->fail_stage = 1u; return 0; }

    /* Save SPI1, SPI0, DCache, and SRAM routing state cleanly */
    static const u32 off[] = {4u, 8u, 0x14u, 0x18u, 0x1cu, 0x20u, 0x24u, 0x28u, 0x3cu, 0x58u, 0x5cu, 0xa8u, 0xe0u, 0x34u};
    u32 save[COUNT(off)];
    if (S1(0u) || (S1(0x34u) & 0x400u) || (S0(0x34u) & 0x100u)) {
        res->fail_stage = 2u;
        return 0;
    }
    for (u32 i = 0u; i < COUNT(off); ++i) save[i] = S1(off[i]);

    u32 sv_dc0 = DC(0u), sv_dc4 = DC(4u);
    u32 sv_s0_34 = S0(0x34u), sv_s0_3c = S0(0x3cu), sv_s0_40 = S0(0x40u);
    u32 sv_s0_44 = S0(0x44u), sv_s0_48 = S0(0x48u), sv_s0_4c = S0(0x4cu);
    u32 sv_s0_50 = S0(0x50u), sv_s0_e4 = S0(0xe4u);
    u32 sv_u0 = EBM_REG(0x600c1004u), sv_u1 = EBM_REG(0x600c1014u);

    /* Configure MSPI Quad pads ONLY (GPIO26=SPICS1, GPIO27..32=Flash/PSRAM Quad).
     * NEVER touch GPIO33..37 on ESP32-S3R2! */
    for (u32 i = 27u; i <= 32u; ++i) PAD(i) = 0xb00u;
    PAD(26u) = 0x900u; /* SPICS1 direct IO_MUX, pull-up, drive 2 */

    static const u32 clocks[] = {0x030103u, 0x050205u, 0x070307u, 0x0b050bu};
    u32 clk20 = clocks[S0(0xecu) & 3u];

    S1(0x34u) = 1u; /* CS0 disabled, CS1 enabled */
    S1(0x14u) = clk20;
    S1(0x3cu) = 0u;
    S1(0xa8u) = 0u;
    S1(0xe0u) = 0u; /* SDR, not OPI DDR */
    ebm_memw();
    delay_us(200u);

    /* 1. Exit QPI (0xF5), Reset (0x66 + 0x99), Read ID (0x9F) with 16-Mbit retry workaround */
    int ok = s1_cmd(0xF5u, 1, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    ok = ok && s1_cmd(0x66u, 0, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    ok = ok && s1_cmd(0x99u, 0, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    delay_us(150u);

    u32 idw[2] = {0u, 0u};
    ok = ok && s1_cmd(0x9Fu, 0, 0u, 24u, 0u, NULL, 0u, idw, 64u);
    if (ok && ebm_quad_psram_decode_size(idw[0]) == 0u) {
        /* AP Memory 16 Mbit PSRAM erratum: first 0x9F acts as wake-up pre-condition */
        ok = s1_cmd(0x9Fu, 0, 0u, 24u, 0u, NULL, 0u, idw, 64u);
    }
    res->id_word0 = idw[0];
    res->id_word1 = idw[1];
    res->detected_bytes = ebm_quad_psram_decode_size(idw[0]);
    res->id_ok = (ok && res->detected_bytes == EBM_QPSRAM_BYTES) ? 1u : 0u;

    /* 2. Direct SPI1 32-bit Write (0x02) + Read (0x03) sanity probe at 0x000000 */
    u32 ref = 0x5a6b7c8du, got = 0u;
    if (res->id_ok) {
        ok = s1_cmd(0x02u, 0, 0u, 24u, 0u, &ref, 32u, NULL, 0u);
        ok = ok && s1_cmd(0x03u, 0, 0u, 24u, 0u, NULL, 0u, &got, 32u);
        res->spi1_probe_val = got;
        res->spi1_probe_ok = (ok && got == ref) ? 1u : 0u;
    }

    /* 3. Enter QPI mode (0x35) so SPI0 can memory-map all 2 MiB via DCache MMU */
    if (res->id_ok && res->spi1_probe_ok) {
        ok = s1_cmd(0x35u, 0, 0u, 0u, 0u, NULL, 0u, NULL, 0u);
    } else {
        ok = 0;
    }

    /* Restore SPI1 immediately so Flash CS0 XIP remains untouched */
    for (u32 i = 0u; i < COUNT(off); ++i) S1(off[i]) = save[i];
    ebm_memw();

    if (!ok) {
        res->fail_stage = res->id_ok ? 4u : 3u;
        return 0;
    }

    /* 4. Configure DCache (32-byte block) & SPI0 QPI SDR SRAM path (0xEB read, 0x38 write) */
    EBM_REG(0x600c0048u) |= 5u;
    DC(0x12cu) = 5u;
    DC(0x148u) = 0x00ffffffu;
    DC(8u) |= 5u;

    if (sv_dc0 & 1u) {
        g_qp_block = (sv_dc0 >> 3) & 3u;
        DC(0u) &= ~1u;
        DC(4u) |= 1u;
        ebm_memw();
    } else {
        EBM_REG(0x600c1014u) &= ~EBM_BIT(3);
        EBM_REG(0x600c1004u) = (EBM_REG(0x600c1004u) & ~0xf0u) | 0x20u;
    }
    DC(0u) = (DC(0u) & ~(7u << 2)) | (1u << 3);
    g_qp_block = 1u;

    S0(0x3cu) |= EBM_BIT(0);
    S0(0x34u) &= ~EBM_BIT(1); /* enable CS1, keep CS0 untouched! */
    S0(0x50u) = clk20;        /* 20 MHz QPI SDR (zero timing-tuning risk) */
    S0(0xdcu) = 0x00000087u;  /* CS setup/hold */
    S0(0xbcu) = 0u;
    S0(0xc0u) = 0u;
    S0(0xc4u) = 0u;
    S0(0xe4u) = 0u;           /* SDR, not DDR */
    S0(0x44u) = 0u;
    S0(0x48u) = (7u << 28) | 0xEBu; /* 8-bit QPI Fast Read 0xEB */
    S0(0x4cu) = (7u << 28) | 0x38u; /* 8-bit QPI Write 0x38 */
    /* CACHE_SCTRL: USR_WCMD(20) | ADDR_24b(23<<14) | RDUMMY_6(5<<6) | USR_RCMD(5) | USR_RD_DUMMY(4) | USR_SRAM_QIO(2) */
    S0(0x40u) = EBM_BIT(20) | (23u << 14) | (5u << 6) | EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2);

    /* Map 32 x 64 KiB MMU pages = full 2 MiB at 0x3C800000..0x3C9FFFFF */
    for (u32 i = 0u; i < 32u; ++i) PAGE(i) = 0x8000u | i;
    ebm_memw();
    int mmu_ok = 1;
    for (u32 i = 0u; i < 32u; ++i) {
        if ((PAGE(i) & 0xffffu) != (0x8000u | i)) { mmu_ok = 0; break; }
    }
    DC(4u) &= ~1u;
    DC(0u) |= 1u;
    ebm_memw();
    if (!mmu_ok || ((DC(0x28u) & 7u) && !dc_sync_done()) ||
        !dc_sync(EBM_QPSRAM_BASE, EBM_QPSRAM_BYTES, 1u)) {
        res->fail_stage = 5u;
        goto cleanup;
    }
    res->map_ok = 1u;

    /* 5. Full 2 MiB (524,288 words) xorshift32 PRBS write + writeback + invalidate + CRC-32C readback */
    volatile u32 *const ram = (volatile u32 *)(uptr)EBM_QPSRAM_BASE;
    const u32 nwords = EBM_QPSRAM_BYTES / 4u;
    const u32 seed = 0x16b02097u;
    res->prbs_seed = seed;

    u32 s = seed;
    u32 tw0 = cycles();
    for (u32 i = 0u; i < nwords; ++i) {
        s = qp_next(s);
        ram[i] = s;
    }
    int wb_ok = dc_sync(EBM_QPSRAM_BASE, EBM_QPSRAM_BYTES, 2u) &&
                dc_sync(EBM_QPSRAM_BASE, EBM_QPSRAM_BYTES, 1u);
    res->write_cyc = cycles() - tw0;
    if (!wb_ok) { res->fail_stage = 6u; goto cleanup; }

    u32 tr0 = cycles();
    u32 bad = 0u;
    u32 crc = 0xffffffffu;
    s = seed;
    for (u32 i = 0u; i < nwords; ++i) {
        u32 v = ram[i];
        s = qp_next(s);
        if (v != s) bad++;
        u8 b4[4] = { (u8)(v & 0xffu), (u8)((v >> 8) & 0xffu), (u8)((v >> 16) & 0xffu), (u8)(v >> 24) };
        crc = ebm_crc32c_update(crc, b4, 4u);
    }
    res->read_cyc = cycles() - tr0;
    res->bad_words = bad;
    res->prbs_crc32c = ~crc;

    /* 6. Fail-closed 1-word mutation negative control at top page (2 MiB - 4 B) */
    ram[nwords - 1u] ^= 0x00000001u;
    (void)dc_sync(EBM_QPSRAM_BASE + EBM_QPSRAM_BYTES - 4096u, 4096u, 2u);
    (void)dc_sync(EBM_QPSRAM_BASE + EBM_QPSRAM_BYTES - 4096u, 4096u, 1u);
    u32 v_mut = ram[nwords - 1u];
    res->neg_mut_caught = (v_mut == (s ^ 1u) && v_mut != s) ? 1u : 0u;

cleanup:
    (void)dc_sync(EBM_QPSRAM_BASE, EBM_QPSRAM_BYTES, 1u);
    DC(0u) &= ~1u;
    DC(4u) |= 1u;
    ebm_memw();
    S0(0x40u) = sv_s0_40;
    S0(0x44u) = sv_s0_44;
    S0(0x48u) = sv_s0_48;
    S0(0x4cu) = sv_s0_4c;
    S0(0x50u) = sv_s0_50;
    S0(0xe4u) = sv_s0_e4;
    S0(0x3cu) = sv_s0_3c;
    S0(0x34u) = sv_s0_34;
    EBM_REG(0x600c1004u) = sv_u0;
    EBM_REG(0x600c1014u) = sv_u1;
    DC(4u) = sv_dc4;
    DC(0u) = sv_dc0;
    ebm_memw();

    res->handoff_ok = s1_exit_qpi_only() ? 1u : 0u;
    res->all_ok = (res->id_ok && res->spi1_probe_ok && res->map_ok &&
                   res->bad_words == 0u && res->neg_mut_caught && res->handoff_ok) ? 1u : 0u;
    return (int)res->all_ok;
}

#else /* EBM_HOST */

int ebm_quad_psram_test(ebm_quad_psram_res_t *res)
{
    (void)res;
    return 0;
}

#endif
