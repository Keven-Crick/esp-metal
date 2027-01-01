/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Receive-only (tx_touched=0) RAM experimental probe for ESP32-C5:
 *   - Read-only silicon audit of HP_SYSTEM_SRAM_USAGE_CONF, MODEM_SYSCON, MODEM_LPCON,
 *     and MODEM_FE_DATA/FE_CTRL registers.
 *   - Empirical window-size (N = 1..4096) & re-arm latency characterization of the hardware
 *     RX IQ accumulator (0x600A044C..0x600A047C).
 *   - Deterministic SRAM burst complex baseband I/Q capture (up to 16,384 (I,Q) pairs) and
 *     continuous real-time interleaved complex I/Q streaming over native USB-Serial/JTAG
 *     in canonical EBM1 CRC-32C format (flags=4 interleaved IQ, codec=0 raw int16).
 *   - Exact kHz fractional-N tuning, auto-lock & exact DC-offset power regression checks,
 *     and rational harmonic/subharmonic LNA ON/OFF multiband survey.
 *
 * STRICTLY ZERO RF TX:
 *   - PMU_XPD_TXRF_I2C (BIT28) == 0, PMU_XPD_TC5G_I2C (BIT24) == 0, and
 *     MODEM_SYSCON_CLK_FE_DAC_EN (BIT21) == 0 verified on every command and frame.
 *   - TX analog I2C blocks 0x67 & 0x6E hard-refused; TX PBUS nodes (5,6,9,10) forced 0.
 *   - Thermal interlock (< 65 C calibrated / raw <= 195) enforced throughout. */
#include "ebm_telemetry.h"
#include "rf_rx.h"

#define IDLE_S          30u
#define IQ_FRAME_PAIRS  256u
#define IQ_FRAME_COMPS  (2u * IQ_FRAME_PAIRS)   /* 512 i16 scalar components */
#define IQ_FRAME_PAY    (2u * IQ_FRAME_COMPS)   /* 1024 payload bytes */
#define IQ_FRAME_BYTES  (28u + IQ_FRAME_PAY)    /* 1052 bytes per EBM1 frame */
#define RING_SLOTS      60u                     /* 63,120 B ring cushion inside 64 KiB */
#define MAX_FRAMES      4000000u                /* their bytes still fit in 32 bits: 2 hours at 125,000 per second */
#define MAX_BURST_PAIRS 16384u                  /* 65,536 B = 16,384 complex (I,Q) pairs */

/* Shared 64 KiB capture / ring buffer (fits cleanly in 128 KiB C5 DRAM region). */
static union {
    i16 burst[2u * MAX_BURST_PAIRS];
    u8  ring[RING_SLOTS][IQ_FRAME_BYTES];
    u32 words; /* so that a frame header can be copied as words */
} g_cap;

static u32 g_cur_mhz  = 2412u;
static u8  g_cur_band = 0u;

static void put_le16(u8 *p, u16 x)
{
    p[0] = (u8)(x & 0xFFu);
    p[1] = (u8)((x >> 8) & 0xFFu);
}

static void put_le32(u8 *p, u32 x)
{
    p[0] = (u8)(x & 0xFFu);
    p[1] = (u8)((x >> 8) & 0xFFu);
    p[2] = (u8)((x >> 16) & 0xFFu);
    p[3] = (u8)((x >> 24) & 0xFFu);
}

static i32 sdiv64_32(i64 num, u32 den)
{
    if (den == 0u) return 0;
    if (num < 0) return -(i32)ebm_udiv64_32((u64)(-num), den);
    return (i32)ebm_udiv64_32((u64)num, den);
}

static i16 clamp_i16(i32 v, u32 *clipped)
{
    if (v > 32767) {
        if (clipped) (*clipped)++;
        return 32767;
    }
    if (v < -32768) {
        if (clipped) (*clipped)++;
        return -32768;
    }
    return (i16)v;
}

static int next_byte(u8 *b)
{
    u32 t0 = cycles();
    while (!try_get(b)) {
        if ((u32)(cycles() - t0) > IDLE_S * (u32)CPU_MHZ * 1000000u) return 0;
    }
    return 1;
}

static int read_dec(u32 digits, u32 *out)
{
    u32 v = 0u;
    for (u32 i = 0u; i < digits; ++i) {
        u8 b = 0u;
        if (!next_byte(&b) || b < '0' || b > '9') return 0;
        v = v * 10u + (u32)(b - '0');
    }
    *out = v;
    return 1;
}

static u32 median_u32(u32 *a, u32 n)
{
    for (u32 i = 1u; i < n; ++i) {
        u32 v = a[i];
        u32 j = i;
        while (j > 0u && a[j - 1u] > v) {
            a[j] = a[j - 1u];
            --j;
        }
        a[j] = v;
    }
    return a[n / 2u];
}

static void dump_i2c_block(const char *tag, u8 block, u32 nregs)
{
    text("I2C_DUMP ");
    text(tag);
    text(" 0x");
    hex2(block);
    text(":");
    for (u32 r = 0u; r < nregs; ++r) {
        put(' ');
        hex2(c5_i2c_ana_read(block, (u8)r));
    }
    newline();
}

static void dump_reg_span(const char *tag, u32 base, u32 count)
{
    text(tag);
    for (u32 i = 0u; i < count; ++i) {
        put(' ');
        hex8(REG(base + 4u * i));
    }
    newline();
}

/* ---- Command 'D': 100% Passive Read-Only Silicon Architecture Audit ---- */
static void cmd_audit_dump(void)
{
    text("AUDIT_HP sram_usage="); hex8(REG(C5_HP_SRAM_USAGE_CONF));
    text(" modem_to_cfg="); hex8(REG(C5_HP_SYSTEM_BASE + 0x24u));
    text(" pmu_rf_pwc="); hex8(REG(C5_PMU_RF_PWC));
    text(" modem_clk1="); hex8(REG(C5_MODEM_SYSCON_BASE + 0x14u));
    newline();

    /* Verified REGDMA-mapped register blocks (strictly read-only). */
    dump_reg_span("AUDIT_SYSCON",  C5_MODEM_SYSCON_BASE, 11u);
    dump_reg_span("AUDIT_LPCON",   C5_MODEM_LPCON_BASE,  20u);
    dump_reg_span("AUDIT_FE_DATA0", C5_MODEM_FE_BASE + 0x400u, 18u);
    dump_reg_span("AUDIT_FE_DATA1", C5_MODEM_FE_BASE + 0x448u, 17u);

    text("AUDIT_FE_CTRL r800="); hex8(REG(C5_MODEM_FE_BASE + 0x800u));
    text(" r870="); hex8(REG(C5_MODEM_FE_BASE + 0x870u));
    text(" r884="); hex8(REG(C5_MODEM_FE_BASE + 0x884u));
    text(" r888="); hex8(REG(C5_MODEM_FE_BASE + 0x888u));
    text(" r88c="); hex8(REG(C5_MODEM_FE_BASE + 0x88Cu));
    text(" r890="); hex8(REG(C5_MODEM_FE_BASE + 0x890u));
    text(" r894="); hex8(REG(C5_MODEM_FE_BASE + 0x894u));
    newline();

    dump_i2c_block("sdm",   C5_I2C_BLK_RFPLL_SDM, 28u);
    dump_i2c_block("ck2g",  C5_I2C_BLK_CKGEN2G,    8u);
    dump_i2c_block("ck6g",  C5_I2C_BLK_CKGEN6G,    7u);
    dump_i2c_block("bbtop", C5_I2C_BLK_BBTOP,     16u);

    (void)c5_rx_tx_is_clean();
    text("AUDIT_DONE tx="); number(c5_rf_tx_touched_count()); newline();
}

/* ---- Commands 'F' and 'T': RX Tuning (MHz and exact kHz) ---- */
static void do_tune(u32 mhz, i32 off_khz, u8 band, i8 tm7_ov)
{
    c5_rfpll_point_t pt;
    c5_rfpll_tune_rx_khz(mhz, off_khz, band, tm7_ov, 3u, -1, 0u, &pt);
    c5_rx_set_lna_vga(band, mhz, 1, band ? 487u : 63u, 0x7Fu);
    delay_us(150u);
    g_cur_mhz  = mhz;
    g_cur_band = band;

    text("TUNED f_mhz="); number(pt.freq_mhz);
    text(" off_khz="); snumber(off_khz);
    text(" b="); number(pt.band_5g);
    text(" vco_x10="); number(pt.vco_mhz_x10);
    text(" sdm="); hex8(pt.sdm_word);
    text(" lock="); number(pt.cal_ok);
    text(" tm7="); number(pt.tm7);
    text(" ret="); number(pt.retries);
    text(" r10="); hex2(pt.reg10);
    text(" r11="); number(pt.reg11_cap);
    text(" r12="); hex2(pt.reg12_st);
    text(" tx="); number(pt.tx_touched);
    newline();
}

static void cmd_tune_short(void)
{
    u32 mhz = 0u;
    u8 band = 0u;
    if (!read_dec(4u, &mhz) || !next_byte(&band) || band < '0' || band > '1') {
        text("TUNE_BAD\n"); flush(); return;
    }
    do_tune(mhz, 0, (u8)(band - '0'), -1);
}

static void cmd_tune_khz(void)
{
    u32 mhz = 0u, off_mag = 0u;
    u8 sign = 0u, band = 0u, tm = 0u;
    if (!read_dec(4u, &mhz) || !next_byte(&sign) || (sign != '+' && sign != '-') ||
        !read_dec(5u, &off_mag) || !next_byte(&band) || band < '0' || band > '1' ||
        !next_byte(&tm) || (tm != '0' && tm != '1' && tm != 'a')) {
        text("TUNE_BAD\n"); flush(); return;
    }
    i32 off = (sign == '-') ? -(i32)off_mag : (i32)off_mag;
    i8 tm7_ov = (tm == 'a') ? -1 : (i8)(tm - '0');
    do_tune(mhz, off, (u8)(band - '0'), tm7_ov);
}

/* ---- Command 'G': LNA ON/OFF and 7-bit Thermometer VGA Gain ---- */
static void cmd_gain(void)
{
    u8 lna_c = 0u, vga_c = 0u;
    if (!next_byte(&lna_c) || lna_c < '0' || lna_c > '1' ||
        !next_byte(&vga_c) || vga_c < '0' || vga_c > '7') {
        text("GAIN_BAD\n"); flush(); return;
    }
    int lna = (int)(lna_c - '0');
    u32 step = (u32)(vga_c - '0');
    u32 vga_therm = (step == 0u) ? 0u : ((1u << step) - 1u);
    c5_rx_set_lna_vga(g_cur_band, g_cur_mhz, lna, g_cur_band ? 487u : 63u, vga_therm);
    delay_us(100u);
    (void)c5_rx_tx_is_clean();
    text("GAIN lna="); number((u32)lna);
    text(" vga="); hex2(vga_therm);
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();
}

/* ---- Command 'W': Empirical Hardware IQ Estimator Window & Timing Characterization ---- */
static void cmd_window_char(void)
{
    static const u8 shifts[11] = { 0u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u, 12u };
    (void)temperature();

    for (int fast = 0; fast <= 1; ++fast) {
        for (u32 si_idx = 0u; si_idx < 11u; ++si_idx) {
            u32 m = (u32)shifts[si_idx];
            u32 denom = 1u << m;
            u32 n_samples = denom - 1u;
            u32 int_cycs[64], loop_cycs[64];
            i32 ii[64], qq[64];
            u32 done_cnt = 0u;
            i64 sum_ii = 0, sum_qq = 0;
            u64 sum_pac_q4 = 0u, sum_pac_old = 0u;

            for (u32 k = 0u; k < 64u; ++k) {
                i32 si = 0, sq = 0;
                u32 ps = 0u, dt_int = 0u;
                u32 t0 = cycles();
                int ok = c5_rx_iq_window(n_samples, fast, &si, &sq, &ps, &dt_int);
                u32 dt_loop = (u32)(cycles() - t0);
                int_cycs[k] = dt_int;
                loop_cycs[k] = dt_loop;
                if (ok) done_cnt++;
                else if (k >= 3u && done_cnt == 0u) break; /* HW does not assert DONE at this N */

                i32 i_q4 = si / (i32)(4u * denom);
                i32 q_q4 = sq / (i32)(4u * denom);
                ii[k] = i_q4;
                qq[k] = q_q4;
                sum_ii += (i64)i_q4;
                sum_qq += (i64)q_q4;

                i32 pac_q4 = c5_rx_calc_power_q4(si, sq, ps, denom);
                sum_pac_q4 += (u64)(pac_q4 > 0 ? pac_q4 : 0);

                /* Old rounded DC-offset formula for direct precision comparison. */
                i32 idc_old = si / (i32)(64u * denom);
                i32 qdc_old = sq / (i32)(64u * denom);
                i32 pac_old = (i32)((ps / denom) << 3) - (idc_old * idc_old + qdc_old * qdc_old);
                if (pac_old < 0) pac_old = 0;
                sum_pac_old += (u64)pac_old;
            }

            u32 n_ran = (done_cnt == 0u) ? 4u : 64u;
            i32 mi = sdiv64_32(sum_ii, n_ran);
            i32 mq = sdiv64_32(sum_qq, n_ran);
            u64 vsum = 0u;
            for (u32 k = 0u; k < n_ran; ++k) {
                i64 di = (i64)ii[k] - (i64)mi;
                i64 dq = (i64)qq[k] - (i64)mq;
                vsum += (u64)(di * di + dq * dq);
            }
            /* vsum is n_ran * 256 * var_1x => ebm_udiv64_32(vsum >> 4, n_ran) is 16 * var_1x (Q4). */
            u32 iq_var_q4 = ebm_udiv64_32(vsum >> 4, n_ran);

            text("WIN_CHAR fast="); number((u32)fast);
            text(" n="); number(denom);
            text(" done="); number(done_cnt);
            text(" int_cyc="); number(median_u32(int_cycs, n_ran));
            text(" loop_cyc="); number(median_u32(loop_cycs, n_ran));
            text(" i_q4="); snumber(mi);
            text(" q_q4="); snumber(mq);
            text(" iq_var_q4="); number(iq_var_q4);
            text(" pac_q4="); number(ebm_udiv64_32(sum_pac_q4, n_ran));
            text(" pac_old="); number(ebm_udiv64_32(sum_pac_old, n_ran));
            text(" tx="); number(c5_rf_tx_touched_count());
            newline();
        }
    }
    text("WIN_DONE tx="); number(c5_rf_tx_touched_count()); newline();
}

/* ---- EBM1 Close Packet Helper ---- */
static int send_ebm1_close(u32 seq, u64 produced_comps, u32 emitted, u32 dropped, int ok)
{
    u8 buf[28u + 25u];
    for (u32 i = 0u; i < sizeof(buf); ++i) buf[i] = 0u;
    buf[0] = 'E'; buf[1] = 'B'; buf[2] = 'M'; buf[3] = '1';
    buf[4] = 1u;
    buf[5] = 1u; /* flags = CLOSE */
    put_le32(buf + 8u, seq);
    put_le32(buf + 20u, 25u);
    put_le32(buf + 28u, (u32)produced_comps);
    put_le32(buf + 32u, (u32)(produced_comps >> 32));
    put_le32(buf + 36u, emitted);
    put_le32(buf + 44u, dropped);
    buf[52u] = (u8)((ok && dropped == 0u && c5_rx_tx_is_clean()) ? 1u : 0u);
    u32 crc = ~c5_crc32c_fast(c5_crc32c_fast(0xFFFFFFFFu, buf, 24u), buf + 28u, 25u);
    put_le32(buf + 24u, crc);
    return c5_usb_write_all(buf, sizeof(buf), 1);
}

/* Wait until a sample is due. If it is already too late, count that, and remember the worst case in CPU cycles. */
static inline void wait_until_due(u32 due, u32 *late, u32 *late_max)
{
    i32 behind = (i32)(cycles() - due);
    if (behind > 0) {
        (*late)++;
        if ((u32)behind > *late_max) *late_max = (u32)behind;
        return;
    }
    while ((i32)(cycles() - due) < 0) {}
}

/* ---- Command 'B<m2><ggg><nnnnn><d0|1>': Deterministic SRAM Burst Complex I/Q Capture ---- */
static void cmd_burst_iq(void)
{
    u32 m = 0u, grid_us = 0u, n_pairs = 0u;
    u8 d_c = 0u;
    if (!read_dec(2u, &m) || !read_dec(3u, &grid_us) || !read_dec(5u, &n_pairs) ||
        !next_byte(&d_c) || d_c < '0' || d_c > '1' || m > 12u) {
        text("BURST_BAD\n"); flush(); return;
    }
    if (n_pairs < IQ_FRAME_PAIRS) n_pairs = IQ_FRAME_PAIRS;
    if (n_pairs > MAX_BURST_PAIRS) n_pairs = MAX_BURST_PAIRS;
    n_pairs = (n_pairs / IQ_FRAME_PAIRS) * IQ_FRAME_PAIRS;

    int fast = (d_c == '0') ? 1 : 0;
    u32 denom = 1u << m;
    u32 n_samples = denom - 1u;
    u32 grid_cyc = grid_us * (u32)CPU_MHZ;
    u32 late = 0u, late_max = 0u, missing = 0u, clipped = 0u;
    i64 sum_i_q4 = 0, sum_q_q4 = 0;
    u64 sum_p = 0u, sum_dc2 = 0u;

    (void)temperature();
    u32 t0 = cycles() + ((grid_cyc > 0u) ? (4u * grid_cyc) : (u32)CPU_MHZ * 20u);

    for (u32 k = 0u; k < n_pairs; ++k) {
        if (grid_cyc > 0u) wait_until_due(t0 + k * grid_cyc, &late, &late_max);
        i32 si = 0, sq = 0;
        u32 ps = 0u;
        int ok = c5_rx_iq_window(n_samples, fast, &si, &sq, &ps, 0);
        if (!ok) missing++;
        i32 iq = si / (i32)(4u * denom);
        i32 qq = sq / (i32)(4u * denom);
        g_cap.burst[2u * k]      = clamp_i16(iq, &clipped);
        g_cap.burst[2u * k + 1u] = clamp_i16(qq, &clipped);
        sum_i_q4 += (i64)iq;
        sum_q_q4 += (i64)qq;
        /* Only sums. Two 64-bit divisions per sample took longer than the window itself, and every sample came late. */
        sum_p   += (u64)ps;
        sum_dc2 += ((u64)((i64)si * si) + (u64)((i64)sq * sq)) >> 8;
    }
    u32 dt_cyc = (u32)(cycles() - t0);
    (void)c5_rx_tx_is_clean();

    u32 n_frames = n_pairs / IQ_FRAME_PAIRS;
    u32 total_wire = n_frames * IQ_FRAME_BYTES + (28u + 25u);

    text("BURST t0="); hex8(t0);
    text(" dt_cyc="); hex8(dt_cyc);
    text(" n_pairs="); number(n_pairs);
    text(" m="); number(m);
    text(" grid_us="); number(grid_us);
    text(" fast="); number((u32)fast);
    text(" late="); number(late);
    text(" late_max="); number(late_max);
    text(" missing="); number(missing);
    text(" clipped="); number(clipped);
    text(" i_dc_q4="); snumber(sdiv64_32(sum_i_q4, n_pairs));
    text(" q_dc_q4="); snumber(sdiv64_32(sum_q_q4, n_pairs));
    text(" pac_q4="); number(c5_rx_mean_power_q4(sum_p, sum_dc2, m, n_pairs));
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();

    text("EBM1_BEGIN "); number(n_frames); text(" "); number(IQ_FRAME_COMPS);
    text(" "); number(total_wire); newline();

    u8 hdr[28];
    int usb_ok = 1;
    for (u32 f = 0u; f < n_frames; ++f) {
        for (u32 i = 0u; i < 28u; ++i) hdr[i] = 0u;
        hdr[0] = 'E'; hdr[1] = 'B'; hdr[2] = 'M'; hdr[3] = '1';
        hdr[4] = 1u;
        hdr[5] = (clipped > 0u) ? 6u : 4u; /* bit2 = interleaved IQ, bit1 = clipped */
        put_le32(hdr + 8u, f);
        put_le32(hdr + 16u, IQ_FRAME_COMPS);
        put_le32(hdr + 20u, IQ_FRAME_PAY);
        const u8 *pay = (const u8 *)&g_cap.burst[f * IQ_FRAME_COMPS];
        u32 crc = ~c5_crc32c_fast(c5_crc32c_fast(0xFFFFFFFFu, hdr, 24u), pay, IQ_FRAME_PAY);
        put_le32(hdr + 24u, crc);
        if (!c5_usb_write_all(hdr, 28u, 0) || !c5_usb_write_all(pay, IQ_FRAME_PAY, 0)) {
            usb_ok = 0;
            break;
        }
    }
    if (usb_ok) {
        usb_ok = send_ebm1_close(n_frames, (u64)n_frames * (u64)IQ_FRAME_COMPS, n_frames, 0u,
                                 (missing == 0u && clipped == 0u));
    }
    text("EBM1_END usb_ok="); number((u32)usb_ok);
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();
}

/* ---- Command 'S<m2><ggg><fffffff><d0|1>': Continuous Real-Time Interleaved I/Q Streaming ---- */
static u32 g_tx_head, g_tx_tail, g_tx_off;

/* Write a piece of a packet into the USB FIFO, if there is room: 8, 16 or 32 bytes. A packet ends after 64 bytes or with its frame. */
static inline void stream_pump_usb(u32 piece)
{
    if (g_tx_tail == g_tx_head) return;
    if (g_tx_off % 64u == 0u && !c5_usb_can_write()) return;
    const u8 *buf = g_cap.ring[g_tx_tail % RING_SLOTS];
    u32 n = IQ_FRAME_BYTES - g_tx_off;
    if (n > piece) n = piece;
    u32 end = g_tx_off + n;
    c5_usb_put_part(buf + g_tx_off, n, end % 64u == 0u || end == IQ_FRAME_BYTES);
    g_tx_off = end;
    if (end == IQ_FRAME_BYTES) {
        g_tx_off = 0u;
        g_tx_tail++;
    }
}

/* The header of frame seq without its CRC. Returns the CRC so far. */
static u32 frame_header(u32 h[7], u32 seq)
{
    u8 *b = (u8 *)h;
    for (u32 i = 0u; i < 7u; ++i) h[i] = 0u;
    b[0] = 'E'; b[1] = 'B'; b[2] = 'M'; b[3] = '1';
    b[4] = 1u;
    b[5] = 4u; /* interleaved IQ */
    put_le32(b + 8u, seq);
    put_le32(b + 16u, IQ_FRAME_COMPS);
    put_le32(b + 20u, IQ_FRAME_PAY);
    return c5_crc32c_fast(0xFFFFFFFFu, b, 24u);
}

static void cmd_stream_iq(void)
{
    u32 m = 0u, grid_us = 0u, n_frames = 0u;
    u8 d_c = 0u;
    if (!read_dec(2u, &m) || !read_dec(3u, &grid_us) || !read_dec(7u, &n_frames) ||
        !next_byte(&d_c) || d_c < '0' || d_c > '1' || m > 12u || grid_us == 0u || n_frames == 0u || n_frames > MAX_FRAMES) {
        text("STREAM_BAD\n"); flush(); return;
    }

    int fast = (d_c == '0') ? 1 : 0;
    u32 denom = 1u << m;
    u32 n_samples = denom - 1u;
    u32 grid_cyc = grid_us * (u32)CPU_MHZ;
    u32 total_wire = n_frames * IQ_FRAME_BYTES + (28u + 25u);

    (void)temperature();
    c5_tsens_power(1);
    const u32 too_hot = c5_tsens_raw_too_hot();
    u32 temp_max = 0u;
    text("EBM1_BEGIN "); number(n_frames); text(" "); number(IQ_FRAME_COMPS);
    text(" "); number(total_wire); newline();
    /* newline() already flushed text so USB FIFO used==0 before raw EBM1 stream starts. */

    g_tx_head = 0u;
    g_tx_tail = 0u;
    g_tx_off  = 0u;

    /* Everything besides the samples is done while the hardware integrates, one piece per sample: half a USB packet, the next
     * frame's header or a look at the temperature. Anywhere else, or in one go, it makes the next sample late. work_max is the longest piece in CPU cycles. */
    u32 next_hdr[7], next_crc = frame_header(next_hdr, 0u), work_max = 0u;

    u32 emitted = 0u, dropped = 0u, late = 0u, late_max = 0u, missing = 0u, clipped = 0u;
    u32 t0 = cycles() + 4u * grid_cyc;
    u32 k_global = 0u;
    u32 mark = t0;
    u64 dt = 0u; /* the cycle counter itself starts again every 17.9 s */

    for (u32 f = 0u; f < n_frames; ++f) {
        int have_slot = ((g_tx_head - g_tx_tail) < RING_SLOTS);
        u8 *fbuf = have_slot ? g_cap.ring[g_tx_head % RING_SLOTS] : 0;
        u32 crc = next_crc;
        u32 f_clip = 0u;

        if (have_slot) for (u32 i = 0u; i < 7u; ++i) ((u32 *)(void *)fbuf)[i] = next_hdr[i];

        for (u32 p = 0u; p < IQ_FRAME_PAIRS; ++p) {
            wait_until_due(t0 + k_global * grid_cyc, &late, &late_max);
            k_global++;

            c5_rx_iq_start(n_samples, fast);
            u32 t_int0 = cycles();
            if (p == 1u) next_crc = frame_header(next_hdr, f + 1u);
            else if (p == 2u && f > 15u) { /* it has settled by then */
                u32 temp = c5_tsens_now();
                if (temp > temp_max) temp_max = temp;
            } else stream_pump_usb(32u);
            u32 work = (u32)(cycles() - t_int0);
            if (work > work_max) work_max = work;
            int ok = 0;
            while ((u32)(cycles() - t_int0) < (u32)CPU_MHZ * 5000u) {
                if (c5_rx_iq_done()) { ok = 1; break; }
            }
            i32 si = 0, sq = 0;
            c5_rx_iq_read_stop(fast, &si, &sq, 0);
            if (!ok) missing++;

            if (have_slot) {
                i16 i_s = clamp_i16(si / (i32)(4u * denom), &f_clip);
                i16 q_s = clamp_i16(sq / (i32)(4u * denom), &f_clip);
                u8 *dst = fbuf + 28u + 4u * p;
                put_le16(dst,      (u16)i_s);
                put_le16(dst + 2u, (u16)q_s);
                crc = c5_crc32c_fast(crc, dst, 4u);
            }
        }

        if (have_slot) {
            if (f_clip > 0u) {
                clipped += f_clip;
                fbuf[5] = 6u; /* interleaved IQ | clipped */
                crc = c5_crc32c_fast(c5_crc32c_fast(0xFFFFFFFFu, fbuf, 24u),
                                     fbuf + 28u, IQ_FRAME_PAY);
            }
            put_le32(fbuf + 24u, ~crc);
            g_tx_head++;
            emitted++;
        } else {
            dropped++;
        }
        u32 now = cycles();
        dt += (u32)(now - mark);
        mark = now;
        if (!c5_rx_tx_is_clean() || temp_max >= too_hot) break;
    }
    c5_tsens_power(0);

    /* Drain remaining ring frames cleanly over USB before sending EBM1 CLOSE. */
    int drain_ok = 1;
    while (g_tx_tail < g_tx_head) {
        u32 w0 = cycles();
        while (!c5_usb_can_write()) {
            if ((u32)(cycles() - w0) > (u32)CPU_MHZ * 10000000u) { drain_ok = 0; break; }
        }
        if (!drain_ok) break;
        stream_pump_usb(32u);
    }
    int close_ok = 0;
    if (drain_ok) {
        close_ok = send_ebm1_close(emitted + dropped,
                                   ((u64)emitted + (u64)dropped) * (u64)IQ_FRAME_COMPS,
                                   emitted, dropped,
                                   (missing == 0u && clipped == 0u && dropped == 0u && temp_max < too_hot));
    }

    text("STREAM t0="); hex8(t0);
    text(" dt_cyc="); hex8((u32)(dt >> 32)); hex8((u32)dt);
    text(" frames="); number(n_frames);
    text(" emitted="); number(emitted);
    text(" dropped="); number(dropped);
    text(" late="); number(late);
    text(" late_max="); number(late_max);
    text(" work_max="); number(work_max);
    text(" temp_c_x100="); snumber(temp_max ? c5_tsens_cal_c_x100(temp_max) : 0);
    text(" missing="); number(missing);
    text(" clipped="); number(clipped);
    text(" close_ok="); number((u32)close_ok);
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();
}

/* ---- Command 'X<m2><cccc><fffffff>': faster, with 4 bits each for I and Q ----
 * One sample every cccc CPU cycles, at least 500. 1,024 samples per frame, packed as codec 2. The mean is taken off first, and the
 * step is the smallest power of two that leaves room for noise. Both are printed before the stream. */
#define FAST_PAIRS 1024u /* 1,024 payload bytes, so a frame is as long as in the other stream */
#define FAST_PROBE 1024u /* windows to find the mean and the step */

static inline u32 pack4(i32 v, u32 *clipped)
{
    if (v > 7) { (*clipped)++; return 7u; }
    if (v < -8) { (*clipped)++; return 8u; }
    return (u32)v & 15u;
}

static void cmd_stream_iq4(void)
{
    u32 m = 0u, grid_cyc = 0u, n_frames = 0u;
    if (!read_dec(2u, &m) || !read_dec(4u, &grid_cyc) || !read_dec(7u, &n_frames) || m > 8u || grid_cyc < 500u ||
        n_frames == 0u || n_frames > MAX_FRAMES) {
        text("STREAM_BAD\n"); flush(); return;
    }
    const u32 fe = C5_MODEM_FE_BASE, down = 2u + m; /* from sums to sixteenths of an ADC step */
    u32 words[2];
    (void)temperature();
    c5_tsens_power(1);
    const u32 too_hot = c5_tsens_raw_too_hot();
    c5_rx_iq_prepare((1u << m) - 1u, words);

    i64 sum_i = 0, sum_q = 0;
    u64 squares = 0u;
    for (u32 k = 0u; k < FAST_PROBE; ++k) {
        c5_rx_iq_again(words);
        delay_us(8u); /* more than the 3.2 us of the longest window */
        i32 i = (i32)REG(fe + 0x464u) >> down, q = (i32)REG(fe + 0x468u) >> down;
        sum_i += i;
        sum_q += q;
        squares += (u64)((i64)i * i) + (u64)((i64)q * q);
    }
    const i32 dc_i = sdiv64_32(sum_i, FAST_PROBE), dc_q = sdiv64_32(sum_q, FAST_PROBE);
    u32 power = ebm_udiv64_32(squares, FAST_PROBE), mean2 = (u32)(dc_i * dc_i) + (u32)(dc_q * dc_q), shift = 0u;
    power = (power > mean2) ? (power - mean2) / 2u : 0u; /* of I or Q alone */
    while (power * 4u > (5u << (2u * shift))) ++shift; /* at most 1.1 steps RMS, so 8 steps are 7 times that */
    const i32 half = shift ? (i32)(1u << (shift - 1u)) : 0;
    text("IQ4 m="); number(m); text(" grid_cyc="); number(grid_cyc); text(" dc_i_q4="); snumber(dc_i); text(" dc_q_q4="); snumber(dc_q);
    text(" power_q8="); number(power); text(" shift="); number(shift); newline();
    text("EBM1_BEGIN "); number(n_frames); text(" "); number(2u * FAST_PAIRS); text(" "); number(n_frames * IQ_FRAME_BYTES + 28u + 25u); newline();

    g_tx_head = g_tx_tail = g_tx_off = 0u;
    u32 next_hdr[7], next_crc = frame_header(next_hdr, 0u);
    ((u8 *)next_hdr)[6] = 2u; /* codec */
    put_le32((u8 *)next_hdr + 16u, 2u * FAST_PAIRS);
    next_crc = c5_crc32c_fast(0xFFFFFFFFu, (u8 *)next_hdr, 24u);
    u32 emitted = 0u, dropped = 0u, late = 0u, late_max = 0u, missing = 0u, clipped = 0u, work_max = 0u, temp_max = 0u, k_global = 0u;
    u32 t0 = cycles() + 8u * grid_cyc, mark = t0;
    u64 dt = 0u;
    for (u32 f = 0u; f < n_frames; ++f) {
        int have_slot = ((g_tx_head - g_tx_tail) < RING_SLOTS);
        u8 *fbuf = have_slot ? g_cap.ring[g_tx_head % RING_SLOTS] : 0, *dst = fbuf + 28u;
        u32 crc = next_crc, f_clip = 0u;
        if (have_slot) for (u32 i = 0u; i < 7u; ++i) ((u32 *)(void *)fbuf)[i] = next_hdr[i];
        for (u32 p = 0u; p < FAST_PAIRS; ++p) {
            wait_until_due(t0 + k_global * grid_cyc, &late, &late_max);
            k_global++;
            c5_rx_iq_again(words);
            u32 t_int0 = cycles();
            if (p - 1u < 3u) { /* the next header, 8 bytes at a time: only the frame number changes */
                u32 part = 8u * (p - 1u);
                if (part == 8u) next_hdr[2] = f + 1u;
                next_crc = c5_crc32c_fast(part ? next_crc : 0xFFFFFFFFu, (u8 *)next_hdr + part, 8u);
            } else if (p == 4u && f > 15u) {
                u32 temp = c5_tsens_now();
                if (temp > temp_max) temp_max = temp;
            } else stream_pump_usb(8u);
            u32 work = (u32)(cycles() - t_int0);
            if (work > work_max) work_max = work;
            while (!(REG(fe + 0x47Cu) & EBM_BIT(16))) {
                if ((u32)(cycles() - t_int0) > (u32)CPU_MHZ * 100u) { missing++; break; }
            }
            i32 i = (i32)REG(fe + 0x464u), q = (i32)REG(fe + 0x468u);
            if (have_slot) {
                u32 b = pack4(((i >> down) - dc_i + half) >> shift, &f_clip) | pack4(((q >> down) - dc_q + half) >> shift, &f_clip) << 4;
                *dst++ = (u8)b;
                crc = c5_crc32c_byte(crc, b);
            }
        }
        if (have_slot) {
            if (f_clip) {
                clipped += f_clip;
                fbuf[5] = 6u;
                crc = c5_crc32c_fast(c5_crc32c_fast(0xFFFFFFFFu, fbuf, 24u), fbuf + 28u, FAST_PAIRS);
            }
            put_le32(fbuf + 24u, ~crc);
            g_tx_head++;
            emitted++;
        } else {
            dropped++;
        }
        u32 now = cycles();
        dt += (u32)(now - mark);
        mark = now;
        if (!c5_rx_tx_is_clean() || temp_max >= too_hot) break;
    }
    c5_tsens_power(0);
    int drain_ok = 1;
    while (drain_ok && g_tx_tail < g_tx_head) {
        u32 w0 = cycles();
        while (!c5_usb_can_write()) if ((u32)(cycles() - w0) > (u32)CPU_MHZ * 10000000u) { drain_ok = 0; break; }
        if (drain_ok) stream_pump_usb(32u);
    }
    int close_ok = drain_ok && send_ebm1_close(emitted + dropped, ((u64)emitted + dropped) * 2u * FAST_PAIRS, emitted, dropped,
                                               missing == 0u && clipped == 0u && dropped == 0u && temp_max < too_hot);
    text("STREAM t0="); hex8(t0);
    text(" dt_cyc="); hex8((u32)(dt >> 32)); hex8((u32)dt);
    text(" frames="); number(n_frames);
    text(" emitted="); number(emitted);
    text(" dropped="); number(dropped);
    text(" late="); number(late);
    text(" late_max="); number(late_max);
    text(" work_max="); number(work_max);
    text(" temp_c_x100="); snumber(temp_max ? c5_tsens_cal_c_x100(temp_max) : 0);
    text(" missing="); number(missing);
    text(" clipped="); number(clipped);
    text(" close_ok="); number((u32)close_ok);
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();
}

/* ---- Command 'K': Auto-Lock (2750/2300 tm7=-1) and Exact DC-Offset Power Regression ---- */
static void cmd_cal_regression_check(void)
{
    static const u32 lock_freqs[5] = { 2275u, 2300u, 2325u, 2750u, 5400u };
    static const u8  lock_bands[5] = { 0u,    0u,    0u,    0u,    1u    };
    (void)temperature();

    for (u32 i = 0u; i < 5u; ++i) {
        u32 ok_cnt = 0u;
        u8 r11_min = 255u, r11_max = 0u, tm7_last = 0u;
        for (u32 t = 0u; t < 10u; ++t) {
            c5_rfpll_point_t pt;
            if (c5_rfpll_tune_rx_khz(lock_freqs[i], 0, lock_bands[i], -1, 3u, -1, 0u, &pt)) {
                ok_cnt++;
            }
            if (pt.reg11_cap < r11_min) r11_min = pt.reg11_cap;
            if (pt.reg11_cap > r11_max) r11_max = pt.reg11_cap;
            tm7_last = pt.tm7;
        }
        text("CAL_LOCK f="); number(lock_freqs[i]);
        text(" b="); number(lock_bands[i]);
        text(" ok="); number(ok_cnt);
        text(" tm7="); number(tm7_last);
        text(" r11_min="); number(r11_min);
        text(" r11_max="); number(r11_max);
        text(" tx="); number(c5_rf_tx_touched_count());
        newline();
    }

    static const u32 pwr_freqs[2] = { 2200u, 4950u };
    static const u8  pwr_bands[2] = { 0u,    1u    };
    for (u32 i = 0u; i < 2u; ++i) {
        c5_rfpll_point_t pt;
        c5_rfpll_tune_rx_khz(pwr_freqs[i], 0, pwr_bands[i], -1, 3u, -1, 0u, &pt);
        c5_rx_set_lna_vga(pwr_bands[i], pwr_freqs[i], 1, pwr_bands[i] ? 487u : 63u, 0x7Fu);
        delay_us(150u);
        u64 s_q4 = 0u, s_old = 0u;
        i32 last_idc = 0, last_qdc = 0;
        for (u32 k = 0u; k < 64u; ++k) {
            c5_rx_meas_t rx;
            c5_rx_measure_power(4095u, &rx);
            s_q4 += (u64)(rx.p_ac_q4 > 0 ? rx.p_ac_q4 : 0);
            i32 pac_old = (i32)((rx.p_raw / rx.samples) << 3) - (rx.i_dc * rx.i_dc + rx.q_dc * rx.q_dc);
            if (pac_old < 0) pac_old = 0;
            s_old += (u64)pac_old;
            last_idc = rx.i_dc;
            last_qdc = rx.q_dc;
        }
        text("CAL_PWR f="); number(pwr_freqs[i]);
        text(" b="); number(pwr_bands[i]);
        text(" lock="); number(pt.cal_ok);
        text(" pac_q4_avg="); number(ebm_udiv64_32(s_q4, 64u));
        text(" pac_old_avg="); number(ebm_udiv64_32(s_old, 64u));
        text(" idc="); snumber(last_idc);
        text(" qdc="); snumber(last_qdc);
        text(" tx="); number(c5_rf_tx_touched_count());
        newline();
    }
    text("CAL_DONE tx="); number(c5_rf_tx_touched_count()); newline();
}

/* ---- Command 'H': Rational Harmonic & Native Multiband LNA ON/OFF Survey ---- */
static void cmd_harmonic_survey(void)
{
    typedef struct {
        const char *tag;
        u32 rf_khz;
        u8  num;
        u8  den;
        u8  band_5g;
    } harm_target_t;

    static const harm_target_t targets[] = {
        { "H1_6_433",    433920u,  1u, 6u, 0u },
        { "H1_5_433",    433920u,  1u, 5u, 0u },
        { "H1_5_462",    462563u,  1u, 5u, 0u },
        { "H1_3_739",    739000u,  1u, 3u, 0u },
        { "H1_3_868",    868000u,  1u, 3u, 0u },
        { "H1_3_915",    915000u,  1u, 3u, 0u },
        { "H1_2_1090",  1090000u,  1u, 2u, 0u },
        { "H1_5_1090_5G",1090000u, 1u, 5u, 1u },
        { "H1_3_1575_5G",1575420u, 1u, 3u, 1u },
        { "H5_6_1842",  1842500u,  5u, 6u, 0u },
        { "NAT_2120",   2120000u,  1u, 1u, 0u },
        { "CTL_2200",   2200000u,  1u, 1u, 0u },
        { "CTL_2275",   2275000u,  1u, 1u, 0u },
        { "NAT_2412",   2412000u,  1u, 1u, 0u },
        { "NAT_2511",   2511000u,  1u, 1u, 0u },
        { "H2_3_3500_5G",3500000u, 2u, 3u, 1u },
        { "H11_6_4200", 4200000u, 11u, 6u, 0u },
        { "CTL_4950_5G",4950000u,  1u, 1u, 1u },
        { "NAT_5220_5G",5220000u,  1u, 1u, 1u },
        { "NAT_5745_5G",5745000u,  1u, 1u, 1u }
    };

    (void)temperature();
    u32 n_tgt = (u32)(sizeof(targets) / sizeof(targets[0]));
    for (u32 i = 0u; i < n_tgt; ++i) {
        c5_harmonic_plan_t hp;
        c5_rfpll_plan_harmonic_khz(targets[i].rf_khz, targets[i].num, targets[i].den,
                                   targets[i].band_5g, &hp);
        c5_rfpll_point_t pt;
        c5_rfpll_tune_rx_khz(hp.lo_mhz, hp.lo_off_khz, hp.band_5g, -1, 3u, -1, 0u, &pt);

        u32 pac_off = 0u, pac_on = 0u, pmax_on = 0u;
        for (int lna = 0; lna <= 1; ++lna) {
            c5_rx_set_lna_vga(hp.band_5g, hp.lo_mhz, lna,
                              hp.band_5g ? 487u : 63u, lna ? 0x7Fu : 0x00u);
            delay_us(120u);
            u64 sum = 0u;
            u32 mx = 0u;
            for (u32 k = 0u; k < 64u; ++k) {
                c5_rx_meas_t rx;
                c5_rx_measure_power(4095u, &rx);
                u32 v = (rx.p_ac_q4 > 0) ? (u32)rx.p_ac_q4 : 0u;
                sum += (u64)v;
                if (v > mx) mx = v;
            }
            if (lna == 0) pac_off = ebm_udiv64_32(sum, 64u);
            else { pac_on = ebm_udiv64_32(sum, 64u); pmax_on = mx; }
        }
        text("HARM "); text(targets[i].tag);
        text(" rf_khz="); number(hp.rf_khz);
        text(" rat="); number(hp.harm_num); put('/'); number(hp.harm_den);
        text(" lo_mhz="); number(hp.lo_mhz);
        text(" off_khz="); snumber(hp.lo_off_khz);
        text(" b="); number(hp.band_5g);
        text(" vco_x10="); number(hp.vco_mhz_x10);
        text(" span="); number(hp.in_vco_span);
        text(" lock="); number(pt.cal_ok);
        text(" tm7="); number(pt.tm7);
        text(" r11="); number(pt.reg11_cap);
        text(" off_q4="); number(pac_off);
        text(" on_q4="); number(pac_on);
        text(" pmax_q4="); number(pmax_on);
        text(" tx="); number(c5_rf_tx_touched_count());
        newline();
    }
    text("HARM_DONE tx="); number(c5_rf_tx_touched_count()); newline();
}

int main(void)
{
    c5_crc32c_table_init();
    u32 ts0 = temperature();
    line("tsens_start", ts0);
    line("tsens_efuse_delta_x10", (u32)c5_tsens_efuse_delta_x10());
    line("tsens_cal_c_x100", (u32)c5_tsens_cal_c_x100(ts0));
    line("READY", 1u);

    command('G');
    send_log();
    ebm_emit_who1("ebm-c5-iq-probe-ram", 0u, 1);
    line("sof16", sof_cycles());

    int rf_ok = c5_rf_rx_init();
    line("rf_init", (u32)rf_ok);
    line("pmu_rf_pwc_init", REG(C5_PMU_RF_PWC));
    line("modem_clk1_init", REG(C5_MODEM_SYSCON_BASE + 0x14u));

    if (rf_ok) {
        u8 b = 0u;
        while (next_byte(&b) && b != 'Q') {
            if      (b == 'P') line("PONG", cycles());
            else if (b == 'D') cmd_audit_dump();
            else if (b == 'F') cmd_tune_short();
            else if (b == 'T') cmd_tune_khz();
            else if (b == 'G') cmd_gain();
            else if (b == 'W') cmd_window_char();
            else if (b == 'B') cmd_burst_iq();
            else if (b == 'S') cmd_stream_iq();
            else if (b == 'X') cmd_stream_iq4();
            else if (b == 'K') cmd_cal_regression_check();
            else if (b == 'H') cmd_harmonic_survey();
        }
    }

    c5_rf_rx_deinit();
    line("tx_touched", c5_rf_tx_touched_count());
    u32 ts_end = temperature();
    line("tsens_end_cal_c_x100", (u32)c5_tsens_cal_c_x100(ts_end));
    line("DONE", ts_end);
    return 0;
}
