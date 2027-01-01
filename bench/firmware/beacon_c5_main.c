/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. ESP32-C5 receive power against time on one channel, for timing Wi-Fi beacons.
 *
 * Receive-only. The host picks the channel and says when to record:
 *   P             reply PONG=<cycle count>, so the host can line up the two clocks
 *   F<mhz><band>  tune, for example F57451 (band 0 = 2.4 GHz path, 1 = 5 GHz path)
 *   R             record WINDOWS readings, one every GRID_US, and send them
 *   Q             receiver off, report, stop
 * Access points send a beacon every 102.4 ms. The 64 us grid makes that exactly 1600 readings.
 *
 * -DFINE measures the same way as the driver but keeps the full resolution, and sends power in sixteenths of the
 * driver's unit. The driver rounds the DC offset to whole units before it squares it, so its power can jump by twice
 * the offset from one reading to the next. That hides weak signals. */
#include "ebm_telemetry.h"
#include "rf_rx.h"

#define GRID_US   64u
#define GRID_CYC  (GRID_US * (u32)CPU_MHZ)
#define WINDOWS   32000u /* 2.048 s, 20 beacon periods */
#define CHUNK     2048u
#define IDLE_S    15u

static u16 g_pow[(WINDOWS + CHUNK / 2u - 1u) / (CHUNK / 2u) * (CHUNK / 2u)];

/* 4-bit exponent, 12-bit mantissa: value = mantissa << exponent. 0xFFFF = no reading. */
static u16 pack_power(i32 p)
{
    u32 v = p > 0 ? (u32)p : 0u, e = 0u;
    while (v > 0xFFFu) {
        v >>= 1;
        ++e;
    }
    return (u16)((e << 12) | v);
}

#ifdef FINE
/* One window of 4096 samples, with the register steps of c5_rx_measure_power(). The sums have to be read before the
 * estimator is stopped, which clears them. With power = p / 2^9 and offset = s / 2^18, sixteen times the power without
 * the offset is p / 2^5 - (i^2 + q^2) / 2^32. */
static int fine_power(c5_rx_meas_t *rx)
{
    const u32 fe = C5_MODEM_FE_BASE;
    REG(fe + 0x450u) &= ~2u; ebm_fence(); delay_us(2u);
    REG(fe + 0x450u) &= ~1u; ebm_fence();
    REG(fe + 0x44Cu) = (REG(fe + 0x44Cu) & 0xF3FFFFFFu) | 0x04000000u;
    u32 r50 = (REG(fe + 0x450u) & 0xFFE7FFFFu) | 0x00100000u;
    REG(fe + 0x450u) = (r50 & 0xFFFE0003u) | (4095u << 2) | 1u; ebm_fence();
    REG(fe + 0x450u) &= ~2u; ebm_fence(); delay_us(2u);
    REG(fe + 0x450u) |= 2u; ebm_fence();
    u32 t0 = cycles();
    while (!(REG(fe + 0x47Cu) & EBM_BIT(16))) if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 5000u) return 0;
    i32 i = (i32)REG(fe + 0x464u), q = (i32)REG(fe + 0x468u);
    u32 p = REG(fe + 0x46Cu);
    REG(fe + 0x450u) &= ~2u; ebm_fence(); delay_us(1u);
    REG(fe + 0x450u) &= ~1u; ebm_fence();
    i32 power = (i32)(p >> 5) - (i32)(u32)(((u64)((i64)i * i) + (u64)((i64)q * q)) >> 32);
    rx->p_ac = power > 0 ? power : 0;
    rx->i_dc = i >> 18;
    rx->q_dc = q >> 18;
    rx->tx_touched = (REG(C5_PMU_RF_PWC) & (C5_PMU_XPD_TXRF_I2C_FORBIDDEN | C5_PMU_XPD_TC5G_I2C)) != 0u ||
                     (REG(C5_MODEM_SYSCON_BASE + 0x14u) & C5_MODEM_CLK_FE_DAC_FORBIDDEN) != 0u;
    return 1;
}
#define MEASURE(rx) fine_power(rx)
#else
#define MEASURE(rx) c5_rx_measure_power(4095u, rx)
#endif

static int next_byte(u8 *b)
{
    u32 t0 = cycles();
    while (!try_get(b)) {
        if ((u32)(cycles() - t0) > IDLE_S * (u32)CPU_MHZ * 1000000u) return 0;
    }
    return 1;
}

static void tune(void)
{
    u32 mhz = 0u;
    u8 b, band;
    for (u32 i = 0u; i < 4u; ++i) {
        if (!next_byte(&b) || b < '0' || b > '9') {
            text("TUNE_BAD\n");
            flush();
            return;
        }
        mhz = mhz * 10u + (u32)(b - '0');
    }
    if (!next_byte(&band) || band < '0' || band > '1') {
        text("TUNE_BAD\n");
        flush();
        return;
    }
    band = (u8)(band - '0');
    c5_rfpll_point_t pt;
    c5_rfpll_tune_rx_ex(mhz, band, -1, 3u, -1, 0u, &pt);
    c5_rx_set_lna_vga(band, mhz, 1, band ? 487u : 63u, 0x7Fu);
    delay_us(150u);
    text("TUNED f="); number(mhz);
    text(" band="); number(band);
    text(" lock="); number(pt.cal_ok);
    text(" cap="); number(pt.reg11_cap);
    text(" tx="); number(pt.tx_touched);
    newline();
}

static void record(void)
{
    c5_rx_meas_t rx;
    u32 late = 0u, missing = 0u, tx = 0u;
    u32 t0 = cycles() + 4u * GRID_CYC;
    for (u32 k = 0u; k < WINDOWS; ++k) {
        u32 due = t0 + k * GRID_CYC;
        if ((i32)(cycles() - due) > 0) ++late;
        while ((i32)(cycles() - due) < 0) {}
        int ok = MEASURE(&rx);
        g_pow[k] = ok ? pack_power(rx.p_ac) : 0xFFFFu;
        if (!ok) ++missing;
        tx |= rx.tx_touched;
    }
    text("REC t0="); hex8(t0);
    text(" n="); number(WINDOWS);
    text(" grid_us="); number(GRID_US);
    text(" late="); number(late);
    text(" missing="); number(missing);
    text(" tx="); number(tx);
#ifdef FINE
    text(" i_dc="); hex8((u32)rx.i_dc);
    text(" q_dc="); hex8((u32)rx.q_dc);
    c5_rx_measure_power(4095u, &rx); /* the driver's own count of transmit bits stays up to date */
    text(" driver="); number((u32)rx.p_ac);
#endif
    newline();
    u32 chunks = (u32)sizeof(g_pow) / CHUNK;
    text("EBM1_STREAM "); number(chunks); text(" power\n");
    flush();
    frames((const u8 *)g_pow, CHUNK, chunks);
}

int main(void)
{
    line("READY", 1u);
    command('G');
    send_log();
    ebm_emit_who1("c5-beacon", 0u, 1);
    line("tsens_cal_c_x100", (u32)c5_tsens_cal_c_x100(temperature()));
    line("rf_init", (u32)c5_rf_rx_init());

    u8 b;
    while (next_byte(&b) && b != 'Q') {
        if (b == 'P') line("PONG", cycles());
        else if (b == 'F') tune();
        else if (b == 'R') record();
    }
    c5_rf_rx_deinit();
    line("tx_touched", c5_rf_tx_touched_count());
    line("DONE", temperature());
    return 0;
}
