/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Is there a setting that drives the mixer of the ESP32-C5 with another fraction of its PLL? For bench/c5_lo_search.py. RAM only and
 * receive-only.
 *
 * The PC names registers and values. For each such step this tunes the PLL afresh, writes the values, listens, and puts the old values back. The PLL sits a
 * little beside a multiple of the chip's own 48 MHz crystal. A mixer that gets another fraction of it shows the line of the crystal at another place.
 *
 * Only the PLL (0x63) and the two clock blocks behind it (0x65 for 5 GHz, 0x68 for 2.4 GHz) can be written. All other blocks are refused here, among them
 * the transmitter's, which the driver refuses as well. Power and clock of the transmitter are checked before and after every write.
 *
 * If the PC falls silent for 10 seconds, or a setting stops the CPU or USB, the watchdog of the low-power part resets the chip. Then the board's own
 * firmware starts, and nobody has to unplug it.
 *
 * Commands, numbers in hex except for n:
 *   T<path><mhz, 4 decimal digits><word, 8><o>  where to tune: path 0 is 2.4 GHz, 1 is 5 GHz. o: setting of the oscillator, 0 or 1, or 2 for whichever locks
 *   D                                           read all registers of the three blocks
 *   W<block, 2><register, 2><bits, 2>           which of these bits of a register can be written?
 *   P<r><n, 2 decimal digits><count><block, 2><register, 2><value, 2> ...
 *                                               one step with 0 to 4 changes. r = 1: switch the path's clock block off and on, so that its divider starts with
 *                                               them. n: thousands of samples (1,024). The answer says what the registers held right before and after
 *                                               listening (got, kept), and all eight of the clock block (clock)
 *   H                                           hang, to see that the watchdog works
 *   Q                                           the end
 *
 * Build: make CHIP=c5 APP=rf_rx TARGET=ram MAIN=../bench/firmware/lo_search_c5_main.c */
#include "ebm_telemetry.h"
#include "rf_rx.h"

#define SAMPLES ((i16 *)0x40830000u) /* 192 KiB behind this program: 49,152 pairs. Only the boot ROM used them */
#define MOST    48u                  /* thousands of samples */
#define PERIOD  480u                 /* CPU cycles from one sample to the next: 500,000 per second */
#define WINDOW  200u                 /* samples in one hardware window, which ends after 98,304 cycles */
#define MISSING 39u                  /* cycles that a restart of it costs */
#define PATIENCE_S 10u

#define LP_WDT_CONFIG1 (C5_LP_WDT_BASE + 0x04u) /* how long stage 0 waits, in units that depend on an eFuse */
#define LP_WDT_FEED    (C5_LP_WDT_BASE + 0x14u)

typedef struct { u8 block, reg, value, was, got, kept, back; } change_t;

static struct { u32 path, mhz, word, oscillator; } g_at;
static c5_rfpll_point_t g_pll;
static u32 g_frames;
static i32 g_left[2];

static inline u32 now(void)
{
    u32 t;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t));
    return t;
}

/* ---- Safety ---- */

/* seconds = 0 switches it off. Stage 0 resets the whole digital system, the low-power part included: action 4 in the technical reference manual. It counts
 * at 136 kHz or somewhat faster, and an eFuse says how many times 2 it multiplies the time by. The reset pulses have to be set as well: esptool leaves them at
 * 100 ns, and then the chip does not reset. 7 is the longest, 3.2 us. */
static void watchdog(u32 seconds)
{
    const u32 more = 1u + (REG(C5_EFUSE_BASE + 0x30u) >> 27 & 3u);
    REG(C5_LP_WDT_WPROTECT) = C5_WDT_WKEY;
    REG(C5_LP_WDT_CONFIG0) &= ~(15u << 28);
    if (seconds) {
        REG(LP_WDT_CONFIG1) = seconds * 136000u >> more;
        REG(LP_WDT_FEED) = EBM_BIT(31);
        REG(C5_LP_WDT_CONFIG0) |= EBM_BIT(31) | 4u << 28 | 7u << 16 | 7u << 13;
    }
    REG(C5_LP_WDT_WPROTECT) = 0u;
    ebm_fence();
}

static void feed(void)
{
    REG(C5_LP_WDT_WPROTECT) = C5_WDT_WKEY;
    REG(LP_WDT_FEED) = EBM_BIT(31);
    REG(C5_LP_WDT_WPROTECT) = 0u;
}

/* The only blocks of the analog bus that this program ever writes by itself. */
static int allowed(u32 block, u32 reg)
{
    return (block == C5_I2C_BLK_RFPLL_SDM && reg < 32u) || ((block == C5_I2C_BLK_CKGEN6G || block == C5_I2C_BLK_CKGEN2G) && reg < 16u);
}

/* Off for good if anything of the transmitter is on. */
static void stay_clean(void)
{
    if (c5_rx_tx_is_clean()) return;
    c5_rf_rx_deinit();
    line("\nTRANSMIT_SETTING tx_touched", c5_rf_tx_touched_count());
    halt(); /* the watchdog ends it */
}

static u8 set(u32 block, u32 reg, u32 value)
{
    if (!allowed(block, reg)) return 0u;
    stay_clean();
    (void)c5_i2c_ana_write((u8)block, (u8)reg, (u8)value);
    stay_clean();
    return c5_i2c_ana_read((u8)block, (u8)reg);
}

/* ---- Listening ---- */

static int tune(void)
{
    static u32 last_path = 2u;
    c5_rfpll_tune_rx_khz(g_at.mhz, 0, (u8)g_at.path, g_at.oscillator < 2u ? (i8)g_at.oscillator : -1, 3u, -1, g_at.word, &g_pll);
    c5_rx_set_lna_vga((u8)g_at.path, g_at.mhz, 1, g_at.path ? 487u : 63u, 0x7Fu);
    delay_us(200u);
    c5_rx_null_offset(g_at.path != last_path, g_left);
    last_path = g_at.path;
    stay_clean();
    return g_pll.cal_ok;
}

static u32 clock_block(void) { return g_at.path ? C5_I2C_BLK_CKGEN6G : C5_I2C_BLK_CKGEN2G; }

static void clock_registers(u8 r[8])
{
    for (u32 k = 0u; k < 8u; ++k) r[k] = c5_i2c_ana_read((u8)clock_block(), (u8)k);
}

/* Bit 0 or 1 of register 19 of the PLL block switches the clock block of a path. Measured: while it is off, the block reads 0, and afterwards it has
 * forgotten what was written to it. So keep its registers, the changed one included, switch it off and on, and write all of them back. Then the reset bits
 * of the 2.4 GHz block, as at the end of every tuning. */
static void start_afresh(void)
{
    const u32 block = clock_block(), on = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 19u);
    u8 r[8];
    clock_registers(r);
    (void)set(C5_I2C_BLK_RFPLL_SDM, 19u, on & ~(1u << g_at.path));
    delay_us(5u);
    (void)set(C5_I2C_BLK_RFPLL_SDM, 19u, on);
    for (u32 k = 0u; k < 8u; ++k) (void)set(block, k, r[k]);
    if (!g_at.path) {
        (void)set(block, 0u, r[0] & ~0x20u);
        (void)set(block, 0u, r[0]);
        (void)set(block, 0u, r[0] | 0x40u);
        (void)set(block, 0u, r[0]);
    }
}

/* n pairs of I and Q, each the sum over 160 values of the converter divided by 256. */
static __attribute__((optimize("O2"), noinline)) void listen(i16 *out, u32 n)
{
    const volatile i32 *const sum_i = (const volatile i32 *)(C5_MODEM_FE_BASE + 0x464u), *const sum_q = (const volatile i32 *)(C5_MODEM_FE_BASE + 0x468u);
    u32 words[2], left = 1u;
    i32 i = 0, q = 0, last_i = 0, last_q = 0;
    c5_rx_iq_prepare(32767u, words);
    u32 due = now();
    for (u32 k = 0u; k <= n; ++k) { /* the first one only begins the first window */
        due += PERIOD;
        while ((i32)(now() - due) < 0) {}
        i = *sum_i;
        q = *sum_q;
        const int fresh = left == WINDOW;
        if (!--left) c5_rx_iq_again(words);
        i32 x = i - last_i, y = q - last_q;
        last_i = i;
        last_q = q;
        if (fresh) { /* cut short by the restart before it */
            x = x / 64 * (i32)(PERIOD * 64u / (PERIOD - MISSING - 15u));
            y = y / 64 * (i32)(PERIOD * 64u / (PERIOD - MISSING));
        }
        if (!left) { left = WINDOW; last_i = last_q = 0; }
        if (k) { *out++ = (i16)(x >> 8); *out++ = (i16)(y >> 8); }
    }
}

/* Take the mean away and make bytes of the rest, as loud as fits. Returns by how many bits it was shifted. */
static u32 to_bytes(u32 n, i32 mean[2])
{
    const i16 *in = SAMPLES;
    u8 *out = (u8 *)SAMPLES;
    i32 sum[2] = { 0, 0 }, most = 0;
    u32 shift = 0u;
    for (u32 k = 0u; k < 2u * n; ++k) sum[k & 1u] += in[k];
    for (u32 c = 0u; c < 2u; ++c) mean[c] = sum[c] / (i32)n;
    for (u32 k = 0u; k < 2u * n; ++k) {
        const i32 v = in[k] - mean[k & 1u];
        if (v > most) most = v;
        if (-v > most) most = -v;
    }
    while (most >> shift > 126) ++shift;
    for (u32 k = 0u; k < 2u * n; ++k) out[k] = (u8)(((in[k] - mean[k & 1u]) >> shift) + 128);
    return shift;
}

static void value(const char *key, u32 v) { text(key); hex2(v); }

static void step(change_t *c, u32 count, u32 restart, u32 thousands)
{
    const u32 n = thousands * 1024u;
    const int lock = tune();
    for (u32 k = 0u; k < count; ++k) {
        c[k].was = c5_i2c_ana_read(c[k].block, c[k].reg);
        (void)set(c[k].block, c[k].reg, c[k].value);
    }
    if (restart) start_afresh();
    delay_us(300u);
    u8 clock[8];
    clock_registers(clock);
    for (u32 k = 0u; k < count; ++k) c[k].got = c5_i2c_ana_read(c[k].block, c[k].reg);
    listen(SAMPLES, n);
    feed();
    stay_clean();
    for (u32 k = 0u; k < count; ++k) c[k].kept = c5_i2c_ana_read(c[k].block, c[k].reg);
    u8 pll[3];
    for (u32 k = 0u; k < 3u; ++k) pll[k] = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, (u8)(10u + k));
    for (u32 k = count; k--;) c[k].back = set(c[k].block, c[k].reg, c[k].was);
    const u32 warm = temperature(); /* stops by itself above 65 C */
    i32 mean[2];
    const u32 shift = to_bytes(n, mean);

    text("\nSTEP lock="); number((u32)lock);
    value(" r10=", pll[0]); value(" r11=", pll[1]); value(" r12=", pll[2]);
    text(" clock=");
    for (u32 k = 0u; k < 8u; ++k) hex2(clock[k]);
    text(" mean="); snumber(mean[0]); put('/'); snumber(mean[1]);
    text(" shift="); number(shift); text(" n="); number(n);
    text(" temp_c_x100="); snumber(c5_tsens_cal_c_x100(warm)); text(" tx="); number(c5_rf_tx_touched_count());
    for (u32 k = 0u; k < count; ++k) {
        value(" b=", c[k].block); value(":", c[k].reg); value(" was=", c[k].was); value(" set=", c[k].value);
        value(" got=", c[k].got); value(" kept=", c[k].kept); value(" back=", c[k].back);
    }
    newline();
    (void)c5_usb_drain();
    const u8 *p = (const u8 *)SAMPLES;
    for (u32 f = 0u; f < thousands; ++f, p += 2048u) {
        u32 h[7] = { 0x314D4245u, 1u, g_frames++, 0u, 1024u, 2048u, 0u }; /* EBM1, pairs of unsigned bytes */
        h[6] = ~c5_crc32c_fast(c5_crc32c_fast(0xFFFFFFFFu, (const u8 *)h, 24u), p, 2048u);
        if (!c5_usb_write_all((const u8 *)h, 28u, 0) || !c5_usb_write_all(p, 2048u, f + 1u == thousands)) return;
    }
    text("SENT"); newline(); /* a short packet, or the PC might wait for the last full one */
}

/* ---- Commands ---- */

static u32 byte(void)
{
    u8 b;
    while (!try_get(&b)) (void)c5_usb_can_write();
    return b;
}

static u32 digits(u32 count, u32 base)
{
    u32 v = 0u;
    while (count--) {
        const u32 b = byte() | 32u;
        v = v * base + (b >= 'a' ? b - 'a' + 10u : b - '0' ) % base;
    }
    return v;
}

static void registers(void)
{
    static const struct { u8 block, count; } k_blocks[3] = { { C5_I2C_BLK_RFPLL_SDM, 32u }, { C5_I2C_BLK_CKGEN6G, 16u }, { C5_I2C_BLK_CKGEN2G, 16u } };
    for (u32 b = 0u; b < 3u; ++b) {
        value("REGS ", k_blocks[b].block);
        for (u32 r = 0u; r < k_blocks[b].count; ++r) value(" ", c5_i2c_ana_read(k_blocks[b].block, (u8)r));
        newline();
    }
}

static void writable(u32 block, u32 reg, u32 which)
{
    u32 mask = 0u;
    const u32 was = c5_i2c_ana_read((u8)block, (u8)reg);
    for (u32 bit = 1u; bit < 256u; bit <<= 1) {
        if (!(which & bit)) continue;
        mask |= (set(block, reg, was ^ bit) ^ was) & bit;
        (void)set(block, reg, was);
    }
    value("WRITABLE ", block); value(":", reg); value(" was=", was); value(" mask=", mask); value(" back=", c5_i2c_ana_read((u8)block, (u8)reg));
    text(" tx="); number(c5_rf_tx_touched_count()); newline();
}

int main(void)
{
    c5_crc32c_table_init();
    line("tsens_start", temperature());
    command('G');
    send_log();
    ebm_emit_who1("ebm-c5-lo-search-ram", 0u, 1);
    watchdog(PATIENCE_S);
    const int ready = c5_rf_rx_init();
    line("rf_init", (u32)ready);
    for (u32 on = (u32)ready; on;) {
        const u32 b = byte();
        if (b == 'T') {
            g_at.path = digits(1u, 10u) & 1u;
            g_at.mhz = digits(4u, 10u);
            g_at.word = digits(8u, 16u);
            g_at.oscillator = digits(1u, 10u);
            const int lock = tune();
            text("TUNED path="); number(g_at.path); text(" mhz="); number(g_at.mhz); text(" word="); hex8(g_at.word); text(" lock="); number((u32)lock);
            value(" r10=", g_pll.reg10); value(" r11=", g_pll.reg11_cap);
            text(" offset="); snumber(g_left[0]); put('/'); snumber(g_left[1]); text(" tx="); number(c5_rf_tx_touched_count()); newline();
        } else if (b == 'D') {
            registers();
            text("DUMPED"); newline();
        } else if (b == 'W') {
            const u32 block = digits(2u, 16u), reg = digits(2u, 16u), which = digits(2u, 16u);
            if (allowed(block, reg)) writable(block, reg, which);
            else { text("REFUSED"); newline(); }
        } else if (b == 'P') {
            change_t c[4];
            const u32 restart = digits(1u, 10u), thousands = digits(2u, 10u), count = digits(1u, 10u);
            int good = g_at.mhz && thousands && thousands <= MOST && count <= 4u;
            for (u32 k = 0u; good && k < count; ++k) {
                c[k].block = (u8)digits(2u, 16u);
                c[k].reg = (u8)digits(2u, 16u);
                c[k].value = (u8)digits(2u, 16u);
                good = allowed(c[k].block, c[k].reg);
            }
            if (good) step(c, count, restart, thousands);
            else { text("REFUSED"); newline(); }
        } else if (b == 'H') {
            text("HANGING"); newline();
            for (;;) {}
        } else if (b == 'Q') on = 0u;
        else continue;
        feed();
    }
    c5_rf_rx_deinit();
    watchdog(0u);
    line("tx_touched", c5_rf_tx_touched_count());
    line("DONE", temperature());
    return 0;
}
