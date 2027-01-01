/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host ASan/UBSan test suite for baremetal/radio/rx_timing.{h,c}. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "rx_timing.h"

static void build_beacon(u8 buf[36], const u8 bssid[6], u16 seq, u64 tsf_us, u16 bi_tu)
{
    memset(buf, 0, 36u);
    buf[0] = 0x80u;
    memset(buf + 4, 0xff, 6u);
    memcpy(buf + 10, bssid, 6u);
    memcpy(buf + 16, bssid, 6u);
    u16 sc = (u16)((seq & 0x0fffu) << 4);
    buf[22] = (u8)(sc & 0xffu);
    buf[23] = (u8)(sc >> 8);
    for (u32 i = 0u; i < 8u; ++i) buf[24u + i] = (u8)(tsf_us >> (8u * i));
    buf[32] = (u8)(bi_tu & 0xffu);
    buf[33] = (u8)(bi_tu >> 8);
    buf[34] = 0x01u;
}

static void test_beacon_parser(void)
{
    const u8 bssid[6] = { 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01 };
    u8 frame[36];
    ebm_beacon_hdr_t h;
    build_beacon(frame, bssid, 0x0abc, 0x0123456789abcdefull, 100u);

    assert(ebm_parse_wifi_beacon(frame, sizeof(frame), &h) == 1);
    assert(h.valid == 1u);
    assert(h.tx_touched == 0u);
    assert(memcmp(h.bssid, bssid, 6u) == 0);
    assert(memcmp(h.src_mac, bssid, 6u) == 0);
    assert(h.seq_num == 0x0abcu);
    assert(h.ap_tsf_us == 0x0123456789abcdefull);
    assert(h.beacon_interval_tu == 100u);

    /* Reject malformed, non-beacon, truncated, and zero-BI inputs. */
    assert(ebm_parse_wifi_beacon(NULL, 36u, &h) == 0);
    assert(ebm_parse_wifi_beacon(frame, 36u, NULL) == 0);
    assert(ebm_parse_wifi_beacon(frame, 35u, &h) == 0);
    frame[0] = 0x50u; /* Probe Response */
    assert(ebm_parse_wifi_beacon(frame, 36u, &h) == 0);
    frame[0] = 0x80u;
    frame[32] = 0u; frame[33] = 0u;
    assert(ebm_parse_wifi_beacon(frame, 36u, &h) == 0);
}

static void test_ts32_unwrapper(void)
{
    ebm_ts32_unwrap_t u;
    ebm_ts32_unwrap_init(&u);

    /* Cross two full 32-bit rollovers (~143 minutes). */
    u64 cur = 0xffff0000ull;
    for (u32 i = 0u; i < 40u; ++i) {
        u64 got = ebm_ts32_unwrap_push(&u, (u32)(cur & 0xffffffffull));
        assert(got == cur);
        cur += 0x10000000ull; /* 268.4 s per step (< 2^31 us) */
    }
    assert(u.high_us > 0x200000000ull);
}

static void test_long_span_no_overflow(void)
{
    /* Verify UBSan-clean OLS over a 4-hour beacon capture (1.44e10 us span) at +15.000 ppm. */
    const u8 bssid[6] = { 0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc };
    ebm_ap_timing_t tr;
    ebm_ap_timing_init(&tr, bssid);

    u8 raw[36];
    for (u32 k = 0u; k < 64u; ++k) {
        /* 225 s between samples => 63 * 225 s = 14,175 s (~3.94 hours) inside 64-pt window. */
        u64 dt_ap = (u64)k * 225000000ull;
        u64 ap_tsf = 1000000ull + dt_ap;
        u64 drift = (dt_ap * 15ull + 500000ull) / 1000000ull;
        u64 mac_u64 = 500000ull + dt_ap + drift;
        build_beacon(raw, bssid, (u16)(k & 0xfffu), ap_tsf, 100u);

        ebm_beacon_obs_t obs;
        memset(&obs, 0, sizeof(obs));
        assert(ebm_parse_wifi_beacon(raw, 36u, &obs.hdr) == 1);
        obs.mac_ts32_us = (u32)(mac_u64 & 0xffffffffull);
        obs.st52_ticks = (mac_u64 << 4) + 5000ull + (u64)((k % 7u) * 48u);
        obs.channel = 36u;
        obs.rssi = -48;
        assert(ebm_ap_timing_push(&tr, &obs) == 1);
    }
    assert(tr.ppm_x1000 >= 14950 && tr.ppm_x1000 <= 15050);
    assert(tr.long_ppm_x1000 >= 14950 && tr.long_ppm_x1000 <= 15050);
    assert(tr.tsf_resid_mad_us <= 1u);
    assert(tr.resets == 0u);
    assert(tr.tx_touched == 0u);

    /* Domain lock rejects positive FreeRTOS dispatch spikes and hits exact min envelope (+5000). */
    u64 locked = ebm_ap_timing_locked_st52(&tr, tr.last_mac_us);
    assert(locked == (tr.last_mac_us << 4) + 5000ull);
}

static void test_formatter_and_self_check(void)
{
    ebm_rx_timing_check_t chk;
    int ok = ebm_rx_timing_self_check(&chk);
    assert(ok == 1);
    assert(chk.passed_mask == 0x1fu);
    assert(chk.hash == EBM_RX_TIMING_CHECK_HASH);
    assert(chk.tx_touched == 0u);

    /* Confirm deterministic repeatability across two runs. */
    ebm_rx_timing_check_t chk2;
    assert(ebm_rx_timing_self_check(&chk2) == 1);
    assert(chk.hash == chk2.hash);

    /* Confirm BSSID mismatch rejection on initialized tracker. */
    const u8 b1[6] = { 0x02, 0, 0, 0x12, 0x34, 0x56 };
    const u8 b2[6] = { 0x02, 0, 0, 0xab, 0xcd, 0xef };
    ebm_ap_timing_t tr;
    ebm_ap_timing_init(&tr, b1);
    u8 raw[36];
    ebm_beacon_obs_t obs;
    memset(&obs, 0, sizeof(obs));
    build_beacon(raw, b1, 1u, 100000ull, 100u);
    assert(ebm_parse_wifi_beacon(raw, 36u, &obs.hdr) == 1);
    obs.mac_ts32_us = 200000u;
    obs.st52_ticks = 3200000ull;
    assert(ebm_ap_timing_push(&tr, &obs) == 1);

    build_beacon(raw, b2, 2u, 202400ull, 100u);
    assert(ebm_parse_wifi_beacon(raw, 36u, &obs.hdr) == 1);
    assert(ebm_ap_timing_push(&tr, &obs) == 0);

    char line[EBM_TIMING_LINE_MAX];
    u32 n = ebm_timing_format_line(&tr, "esp32c3", line);
    assert(n > 40u && n < EBM_TIMING_LINE_MAX);
    assert(strstr(line, "TIME1 chip=esp32c3 bssid=02:00:00:12:34:56") == line);
    assert(strstr(line, " tx=0\n") != NULL);

    /* Host stubs must fail closed (return 0) without touching hardware addresses. */
    assert(ebm_rx_timing_hw_init() == 0);
    u64 tmp = 0ull;
    assert(ebm_rx_timing_read_systimer52(&tmp) == 0);
    assert(ebm_rx_timing_read_timg0_54(&tmp) == 0);

    printf("RX_TIMING_HOST_PASS mask=0x%x hash=0x%08x s0_ppm=%d s0_tsf_mad=%u s0_bi_mad=%u s1_ppm=%d s3_rel_ppm=%d s3_mad_ns=%u tx=0\n",
           chk.passed_mask, chk.hash, chk.scene0_ppm_x1000, chk.scene0_tsf_mad_us,
           chk.scene0_bi_mad_us, chk.scene1_ppm_x1000, chk.scene3_rel_ppm_x1000,
           chk.scene3_resid_mad_ns);
}

static void test_observatory_24h_and_large_count(void)
{
    /* Regression test: 64 pairs spanning 23.625 hours (1350 s step) at +1.000 ppm in 16 MHz
     * SYSTIMER ticks (xs=18, ys=0; previously overflowed sxx << 18). */
    ebm_obs_pair_t p64[64];
    u64 a0 = 100000000ull;
    i64 true_off = -9876543ll;
    for (u32 i = 0u; i < 64u; ++i) {
        u64 dt_us = (u64)i * 1350000000ull; /* 1350 s step => 23.625 h total span */
        u64 da_st = dt_us << 4;             /* 16 MHz SYSTIMER ticks */
        u64 drift_st = (da_st + 500000ull) / 1000000ull; /* +1.000 ppm */
        p64[i].ap_tsf_us = 1000000ull + dt_us;
        p64[i].board_a_st52 = a0 + da_st;
        p64[i].board_b_st52 = (u64)((i64)a0 + true_off) + da_st + drift_st;
    }
    ebm_obs_align_t al;
    assert(ebm_observatory_align_pair(p64, 64u, &al) == 1);
    assert(al.valid == 1u);
    assert(al.tx_touched == 0u);
    assert(al.rel_ppm_x1000 >= 995 && al.rel_ppm_x1000 <= 1005);
    assert(al.resid_mad_ns <= 100u);
    assert(al.offset_st52_at_t0 >= true_off - 2 && al.offset_st52_at_t0 <= true_off + 2);

    /* Multi-week span (xs > 20, testing no arbitrary d>20 clamp): 30 days at -2.500 ppm. */
    for (u32 i = 0u; i < 64u; ++i) {
        u64 dt_us = (u64)i * 40000000000ull; /* 40,000 s step => ~29.17 days */
        u64 da_st = dt_us << 4;
        u64 drift_st = (da_st * 25ull + 5000000ull) / 10000000ull; /* -2.500 ppm */
        p64[i].ap_tsf_us = 5000000ull + dt_us;
        p64[i].board_a_st52 = a0 + da_st;
        p64[i].board_b_st52 = a0 + 500000ull + da_st - drift_st;
    }
    assert(ebm_observatory_align_pair(p64, 64u, &al) == 1);
    assert(al.rel_ppm_x1000 >= -2510 && al.rel_ppm_x1000 <= -2490);
    assert(al.resid_mad_ns <= 200u);

    /* Large count > 64 (512 pairs over 24 hours at -12.345 ppm): verifies count-bounded cap
     * and 128-bit sum accumulation without overflow under UBSan. */
    static ebm_obs_pair_t p512[512];
    for (u32 i = 0u; i < 512u; ++i) {
        u64 dt_us = (u64)i * 168750000ull; /* 168.75 s step => 23.95 h */
        u64 da_st = dt_us << 4;
        u64 drift_st = (da_st * 12345ull + 500000000ull) / 1000000000ull;
        p512[i].ap_tsf_us = 100000ull + dt_us;
        p512[i].board_a_st52 = a0 + da_st;
        p512[i].board_b_st52 = a0 + 777777ull + da_st - drift_st;
    }
    assert(ebm_observatory_align_pair(p512, 512u, &al) == 1);
    assert(al.rel_ppm_x1000 >= -12355 && al.rel_ppm_x1000 <= -12335);
    assert(al.resid_mad_ns <= 100u);

    /* ys > xs case: huge steep slope (500,000 ppm = 50% faster clock, saturation-safe). */
    for (u32 i = 0u; i < 16u; ++i) {
        u64 da_st = (u64)i * 1000000ull; /* x_max = 1.5e7 (xs=1) */
        u64 db_st = (u64)i * 50000000ull; /* y_span = 7.35e8 (ys=7 => ys > xs) */
        p64[i].ap_tsf_us = 1000ull + i;
        p64[i].board_a_st52 = 1000ull + da_st;
        p64[i].board_b_st52 = 2000ull + db_st;
    }
    assert(ebm_observatory_align_pair(p64, 16u, &al) == 1);
    assert(al.rel_ppm_x1000 == 0x7fffffff); /* saturates cleanly without UB */
}

int main(void)
{
    test_beacon_parser();
    test_ts32_unwrapper();
    test_long_span_no_overflow();
    test_observatory_24h_and_large_count();
    test_formatter_and_self_check();
    return 0;
}
