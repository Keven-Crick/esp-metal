/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Flash XIP outer orchestration and cache-miss Flash-XIP contention trigger for edma40_zero_discard.
 * All XIP-resident functions avoid cross-window direct call0 by using inline CCOUNT reads
 * and indirect volatile function pointers for every IRAM <-> Flash XIP boundary crossing. */
#include "zero_discard_xip.h"

#if HF
#define XIP_CODE  __attribute__((section(".xcode"), noinline, noclone, used))
#define XIP_CONST __attribute__((section(".xconst"), used))
#else
#define XIP_CODE  __attribute__((noinline, noclone, used))
#define XIP_CONST __attribute__((used))
#endif

/* 4,096-byte (128 x 32-byte DCache lines) deterministic constant table in Flash .xconst. */
#define R16(b) \
    (((b)+0u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+1u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+2u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+3u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+4u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+5u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+6u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+7u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+8u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+9u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+10u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+11u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+12u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+13u)*0x9e3779b1u ^ 0x51a7c0deu), \
    (((b)+14u)*0x9e3779b1u ^ 0x51a7c0deu), (((b)+15u)*0x9e3779b1u ^ 0x51a7c0deu)

#define R64(b)   R16((b)+0u), R16((b)+16u), R16((b)+32u), R16((b)+48u)
#define R256(b)  R64((b)+0u), R64((b)+64u), R64((b)+128u), R64((b)+192u)

XIP_CONST const u32 zero_discard_xconst_table[ZERO_DISCARD_XCONST_WORDS] = {
    R256(0u), R256(256u), R256(512u), R256(768u)
};

static inline u32 xip_ccount(void)
{
    u32 t;
    __asm__ volatile("rsr.ccount %0" : "=a"(t) :: "memory");
    return t;
}

/* Unrolled XIP code block spanning ~1.5 KiB (~96 16-byte ICache lines) in .xcode. */
XIP_CODE static u32 zero_discard_xip_icache_sweep(u32 x)
{
#pragma GCC unroll 64
    for (u32 i = 0u; i < 64u; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x += (i + 1u) * 0x9e3779b9u;
    }
    return x;
}

XIP_CODE static u32 zero_discard_xip_const_checksum_impl(const volatile u32 *tbl)
{
    u32 h = 0x811c9dc5u;
    for (u32 i = 0u; i < ZERO_DISCARD_XCONST_WORDS; ++i) {
        h ^= tbl[i];
        h = (h << 5) ^ (h >> 27) ^ 0x01000193u;
    }
    return h;
}

/* Executed strictly from Flash XIP (0x42008xxx in TARGET=flash) right after ICache+DCache
 * invalidation: raises VSYNC=1 from Flash XIP and immediately misses on Flash .xcode
 * ICache lines + 64 KiB of Flash MMU page-0 DCache lines (0x3c000000..0x3c00ffff, 2x the
 * 32 KiB DCache so misses never warm out) on SPI0 for dur_cyc CPU cycles. */
XIP_CODE static u32 zero_discard_xip_trigger_impl(volatile u32 *vsync_reg, u32 vsync_hi,
                                                  const volatile u32 *tbl, u32 dur_cyc,
                                                  u32 *out_elapsed_cyc, u32 *out_lines)
{
    /* Raise VSYNC=1 directly from Flash XIP instruction stream. */
    *vsync_reg = vsync_hi;
    __asm__ volatile("memw" ::: "memory");

    u32 t0 = xip_ccount();
    u32 acc = 0x13a051a7u;
    u32 lines = 0u;
#if HF
    const volatile u32 *flash_p0 = (const volatile u32 *)(uptr)0x3c000000u;
    u32 mask = 0x3fffu; /* 64 KiB = 16,384 words = 2,048 x 32-byte Flash DCache lines */
    (void)tbl;
#else
    const volatile u32 *flash_p0 = tbl;
    u32 mask = ZERO_DISCARD_XCONST_WORDS - 1u;
#endif

    /* Pull ~96 Flash .xcode ICache lines through SPI0 right at VSYNC=1. */
    acc = zero_discard_xip_icache_sweep(acc);

    /* Continuously walk 32-byte Flash DCache lines (40 MHz DIO SPI0 misses) for dur_cyc. */
    while ((u32)(xip_ccount() - t0) < dur_cyc) {
        acc ^= flash_p0[(lines * 8u) & mask];
        acc = (acc << 7) | (acc >> 25);
        lines++;
    }
    if (out_elapsed_cyc) *out_elapsed_cyc = xip_ccount() - t0;
    if (out_lines) *out_lines = lines;
    return acc;
}

/* Genuine Flash-XIP outer orchestrator for Regime B: runs loop & reads .xconst in Flash XIP,
 * calling the IRAM-pinned capture routine via ops->run_cell_fn (indirect callx0). */
XIP_CODE static int zero_discard_xip_orch_b_impl(const ZeroDiscardXipOps *ops,
                                                 const ZeroDiscardCellCfg *cfgs, u32 n_cfgs,
                                                 const volatile u32 *tbl,
                                                 u32 *out_xip_crc, u32 *out_const_xor)
{
    int all_ok = 1;
    u32 cxor = 0u;
    for (u32 i = 0u; i < n_cfgs; ++i) {
        /* Touch Flash .xconst and Flash .xcode right before invoking IRAM capture. */
        cxor ^= tbl[(i * 19u) & (ZERO_DISCARD_XCONST_WORDS - 1u)];
        cxor = zero_discard_xip_icache_sweep(cxor ^ i);
        int (*volatile run_fn)(const ZeroDiscardCellCfg *) = ops->run_cell_fn;
        all_ok &= run_fn(&cfgs[i]);
    }
    u32 (*volatile xrun)(u32) = ops->xip_run_fn;
    u32 xcrc = xrun ? xrun(0x51a7c0deu) : 0u;
    if (out_xip_crc) *out_xip_crc = xcrc;
    if (out_const_xor) *out_const_xor = cxor;
    return all_ok;
}

u32 zero_discard_xip_orch_addr(void)  { return (u32)(uptr)zero_discard_xip_orch_b_impl; }
u32 zero_discard_xip_trig_addr(void)  { return (u32)(uptr)zero_discard_xip_trigger_impl; }
u32 zero_discard_xip_const_addr(void) { return (u32)(uptr)zero_discard_xconst_table; }

/* Independent SRAM-side reference calculation matching zero_discard_xconst_table formula. */
u32 zero_discard_xip_const_checksum_ref(void)
{
    u32 h = 0x811c9dc5u;
    for (u32 i = 0u; i < ZERO_DISCARD_XCONST_WORDS; ++i) {
        u32 v = (i * 0x9e3779b1u) ^ 0x51a7c0deu;
        h ^= v;
        h = (h << 5) ^ (h >> 27) ^ 0x01000193u;
    }
    return h;
}

u32 zero_discard_xip_call_const_checksum(void)
{
    u32 (*volatile fn)(const volatile u32 *) = zero_discard_xip_const_checksum_impl;
    return fn(zero_discard_xconst_table);
}

u32 zero_discard_xip_call_trigger(volatile u32 *vsync_reg, u32 vsync_hi, u32 dur_cyc,
                                  u32 *out_elapsed_cyc, u32 *out_lines)
{
    u32 (*volatile fn)(volatile u32 *, u32, const volatile u32 *, u32, u32 *, u32 *) =
        zero_discard_xip_trigger_impl;
    return fn(vsync_reg, vsync_hi, zero_discard_xconst_table, dur_cyc, out_elapsed_cyc, out_lines);
}

int zero_discard_xip_call_orch_b(const ZeroDiscardXipOps *ops, const ZeroDiscardCellCfg *cfgs, u32 n_cfgs,
                                 u32 *out_xip_crc, u32 *out_const_xor)
{
    int (*volatile fn)(const ZeroDiscardXipOps *, const ZeroDiscardCellCfg *, u32,
                       const volatile u32 *, u32 *, u32 *) = zero_discard_xip_orch_b_impl;
    return fn(ops, cfgs, n_cfgs, zero_discard_xconst_table, out_xip_crc, out_const_xor);
}
