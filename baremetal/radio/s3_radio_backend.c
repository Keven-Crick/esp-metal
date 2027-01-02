/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. The registers behind ebm_radio.h on the ESP32-S3. Receive-only.
 *
 * Espressif publishes the registers for power, clocks and the internal bus, but not those of the radio itself. The values marked LIB below derive from analysis
 * of its library esp-phy-lib, commit cecd9b9, which is under Apache-2.0. So this file is under that licence only. The library is neither linked nor needed.
 * The order of the receive chain and how the capacitor of the oscillator is searched follow measurements that h0m3us3r (eSpDR, 0BSD) and simantic-dev
 * (esp-open-radio, MIT) have published. All of it came here through a hardware specification. The code is our own.
 *
 * The analog part is switched through a port of its own, the PBUS. It takes a word only on a strobe. Before the first one its contents are undefined, and the
 * power of the transmitter is among them. So the driver takes that port first of all, switches everything off, and never lets go of it. */
#include "radio_internal.h"

#define RTC_ANA_CONF  0x60008034u /* power: [31] PLL, [30] clock generator, [28] receive chain and PBUS, [27] trim registers of the transmitter */
#define RTC_DIG_PWC   0x60008090u /* [17] the modem has no power */
#define RTC_DIG_ISO   0x60008094u /* [28] the modem is cut off */
#define ANA_BUS       0x6000E004u /* block | register << 8 | data << 16, [24] write, [25] busy, [26] read */
#define ANA_SELECT    0x6000E044u /* [22:8], one per block: 0 addresses it */
#define ANA_ROUTE     0x6000E048u /* [16:4], one per block: 1 makes it listen to the other bus, which core/voltage.c uses */
#define PLL_OWNER     0x6000E0C4u /* [25] software sets the PLL. LIB */
#define BASEBAND      0x6002600Cu /* [28] and [1] on, [3:2] width */
#define MODEM_CLOCKS  0x60026014u /* bit 6, the clock of the Wi-Fi MAC, drives the capture unit */
#define MODEM_RESET   0x60026018u
#define TONE_1        0x60006040u /* [18] test tone of the transmitter */
#define TONE_2        0x60006044u
#define FE_RECEIVE    0x6000608Cu /* [26:25] LIB */
#define FE_WIDTH      0x60006100u /* [21:16] LIB */
#define PBUS          0x60006104u /* [0] software has it, [1] strobe, [5:2] group, [14:6] value, [16:15] index */
#define PBUS_MODE     0x6000610Cu /* [27] hardware drives it. [4] and [2] belong to the power amplifier */
#define FE_SWITCH     0x60006110u /* each 2 bits: [9:8] receiver, [11:10] transmitter, [15:14] and [17:16] their clocks. [31] the PBUS is busy. [24] LIB */
#define PBUS_BACK_1   0x60006118u
#define PBUS_BACK_2   0x6000611Cu
#define PBUS_BACK_3   0x60006120u
#define PBUS_BACK_4   0x60006124u
#define AGC_1         0x6001C01Cu
#define AGC_2         0x6001C034u
#define AGC_3         0x6001C080u
#define TEMP_SENSOR   0x60008850u /* [7:0] reading, [8] ready, [23:22] power, [24] take a reading */
#define SENSOR_CLOCK  0x60008904u

#define POWER_RECEIVE (1u << 31 | 1u << 30 | 1u << 28)
#define POWER_TRIMS   (1u << 27)
#define TONE_ON       (1u << 18)
#define PA_BITS       (1u << 4 | 1u << 2)
#define RESET_BITS    0x2A1Fu
#define CODES         384u /* of the capacitor. From here on they only repeat the last part of the bank */

enum { OFF = 2, ON = 3 }; /* in FE_SWITCH. 0 leaves it to the hardware, so the transmitter never gets that */

static const ebm_radio_band_t bands[] = {
    { 1842000000u, 2250000000u, 5, EBM_RADIO_FUNDAMENTAL | EBM_RADIO_LO_DIV_5_6, 2u, 4u },
    { 2250000000u, 2780000000u, 6, EBM_RADIO_FUNDAMENTAL, 4u, 4u },
};
/* The curve is the mean of two boards, which are 20 codes apart at the lower end. One reaches down to 2203 MHz and the other at least to 2215. There the lock can be
 * read, so a chip that does not get that far says so. */
const radio_synth_t radio_synth = { 30000000u, 16u, 0u, 2195000000u, 2799000000u, 2195000000u, 2780000000u, 5054u, 648u, bands, sizeof bands / sizeof *bands };

int ebm_radio_caps(ebm_radio_caps_t *out)
{
    static const ebm_radio_format_t streams[] = { { 250000u, 8u }, { 500000u, 4u } };
    static const ebm_radio_format_t bursts[] = { { 16000000u, 4u }, { 8000000u, 4u }, { 5333333u, 4u }, { 80000000u, 10u }, { 40000000u, 10u }, { 16000000u, 10u } };
    if (!out) return EBM_RADIO_RANGE;
    out->chip = "ESP32-S3";
    out->rx_only = 1u;
    out->modes = EBM_RADIO_CONTINUOUS | EBM_RADIO_BURST;
    out->tick_hz = 16000000u;
    out->gain_max = RADIO_GAIN_MAX;
    out->band = bands;
    out->bands = sizeof bands / sizeof *bands;
    out->stream = streams;
    out->streams = sizeof streams / sizeof *streams;
    out->burst = bursts;
    out->bursts = sizeof bursts / sizeof *bursts;
    return EBM_RADIO_OK;
}

/* ---- Transmitter ---- */

/* The only place that writes this register. The transmitter and its clock are always forced off. The clock of the receiver always runs, because without it the
 * samples stand still. */
static void front_end(u32 receiver)
{
    put_bits(FE_SWITCH, 0x3CF00u | 1u << 24, 1u << 24 | (u32)OFF << 16 | (u32)ON << 14 | (u32)OFF << 10 | receiver << 8);
}

u32 radio_tx_failed(void)
{
    const u32 s = RD(FE_SWITCH), base = RD(PBUS_BACK_1) & 511u;
    u32 bad = 0u;
    if ((s >> 10 & 3u) != OFF) bad |= 1u << 0;
    if ((s >> 16 & 3u) != OFF) bad |= 1u << 1;
    if (RD(PBUS_BACK_3) & 511u) bad |= 1u << 2;
    if (RD(PBUS_BACK_4) & 511u) bad |= 1u << 3;
    if (base && base != 0x189u) bad |= 1u << 4;
    if (RD(PBUS_MODE) & PA_BITS) bad |= 1u << 5;
    if ((RD(TONE_1) | RD(TONE_2)) & TONE_ON) bad |= 1u << 6;
    /* Condition 8 is one of the finished image: tools/radio_tx_audit.py. */
    if (RD(RTC_ANA_CONF) & POWER_TRIMS) bad |= 1u << 8;
    return bad;
}

/* ---- Internal bus to the analog registers ---- */

/* One bit for each register that may be written, from 0 on. All others can hurt the chip or its USB link, or nobody knows what they do. Nothing in block 0x6B, the
 * trims of the transmitter. */
static int may_write(u32 block, u32 reg)
{
    static const u32 regs[10][2] = {
        { 1u << 8, 0u },                                    /* 0x61: one bit of this starts the RC measurement */
        { 0xF1Fu, 0u },                                     /* 0x62: oscillator */
        { 0x3Bu, 0u },                                      /* 0x63: frequency */
        { 1u << 4 | 1u << 8, 0u },                          /* 0x64 */
        { 1u << 0, 0u },                                    /* 0x65: divider */
        { 1u << 4 | 1u << 9 | 1u << 10, 0u },               /* 0x66: system PLL, only what concerns the converter */
        { 0xFFF0F0F4u, 0x1FF333Fu },                        /* 0x67: filters */
        { 0u, 0u }, { 0u, 0u },
        { 1u << 0 | 1u << 1 | 1u << 4 | 1u << 6, 0u } };    /* 0x6A: bias and RC measurement */
    return block >= 0x61u && block <= 0x6Au && reg < 64u && (regs[block - 0x61u][reg / 32u] >> reg % 32u & 1u);
}

static int bus_idle(void)
{
    const u32 t = cycles();
    while (RD(ANA_BUS) & 1u << 25) if (cycles() - t > CPU_MHZ * 1000u) return 0;
    return 1;
}

static int transfer(u32 block, u32 request)
{
    static const u8 select[11] = { 22u, 11u, 9u, 8u, 16u, 17u, 10u, 0u, 0u, 13u, 12u }; /* 0x61 to 0x6B */
    if (block < 0x61u || block > 0x6Bu || !select[block - 0x61u]) return 0;
    put_bits(ANA_SELECT, 0x7FFFu << 8, (0x7FFFu << 8) & ~(1u << select[block - 0x61u]));
    if (!bus_idle()) return 0;
    WR(ANA_BUS, request | block);
    return bus_idle();
}

int radio_ana_read(u32 block, u32 reg, u32 *value)
{
    if (!transfer(block, 1u << 26 | reg << 8)) { *value = 0u; return 0; }
    *value = RD(ANA_BUS) >> 16 & 255u;
    return 1;
}

int radio_ana_write(u32 block, u32 reg, u32 value)
{
    return may_write(block, reg) && transfer(block, 1u << 24 | (value & 255u) << 16 | reg << 8);
}

int radio_ana_bits(u32 block, u32 reg, u32 msb, u32 lsb, u32 value)
{
    const u32 mask = ((2u << (msb - lsb)) - 1u) << lsb;
    u32 old;
    return radio_ana_read(block, reg, &old) && radio_ana_write(block, reg, (old & ~mask) | (value << lsb & mask));
}

/* ---- PBUS ---- */

u32 radio_pbus_read(u32 group, u32 index)
{
    switch (group * 4u + index) {
    case 1u:  return RD(PBUS_BACK_1) >> 9 & 511u;  /* (0,1) */
    case 5u:  return RD(PBUS_BACK_1) & 511u;       /* (1,1) */
    case 6u:  return RD(PBUS_BACK_2) >> 18 & 511u; /* (1,2) */
    case 9u:  return RD(PBUS_BACK_2) >> 9 & 511u;  /* (2,1) */
    case 10u: return RD(PBUS_BACK_2) & 511u;       /* (2,2) */
    case 13u: return RD(PBUS_BACK_3) >> 18 & 511u; /* (3,1) */
    case 14u: return RD(PBUS_BACK_3) >> 9 & 511u;  /* (3,2) */
    case 17u: return RD(PBUS_BACK_3) & 511u;       /* (4,1) */
    case 21u: return RD(PBUS_BACK_4) & 511u;       /* (5,1) */
    default:  return 0xFFFFu;
    }
}

/* Groups 4 and 5 are the power of the transmitter and get nothing but 0. (1,1) has one value for receiving and one for transmitting. */
int radio_pbus(u32 group, u32 index, u32 value)
{
    if (group > 5u || index - 1u > 1u || value > 511u) return 0;
    if ((group >= 4u && value) || (group == 1u && index == 1u && value && value != 0x189u)) return 0;
    const u32 word = (RD(PBUS) & ~0x1FFFFu) | index << 15 | value << 6 | group << 2 | 1u;
    WR(PBUS, word);
    WR(PBUS, word | 2u);
    delay_us(1u);
    const u32 t = cycles();
    while (RD(FE_SWITCH) >> 31) if (cycles() - t > CPU_MHZ * 100u) { WR(PBUS, word); return 0; }
    WR(PBUS, word);
    const u32 back = radio_pbus_read(group, index);
    return back == value || back == 0xFFFFu;
}

static int pbus_all_off(void)
{
    for (u32 g = 6u; g--;) /* the transmitter's groups first */
        for (u32 i = 1u; i <= 2u; ++i) if (!radio_pbus(g, i, g == 2u || g == 3u ? 0x100u : 0u)) return 0;
    return 1;
}

/* ---- Receive chain ---- */

int radio_receiver(ebm_radio_t *r, int on)
{
    u32 coarse, rf;
    if (!on) {
        front_end(OFF);
        return radio_pbus(1u, 1u, 0u) & radio_pbus(1u, 2u, 0u) & radio_pbus(0u, 1u, 0u);
    }
    radio_gain_words(r->gain ? r->gain : RADIO_GAIN_START, &coarse, &rf);
    int ok = radio_pbus(4u, 1u, 0u) & radio_pbus(5u, 1u, 0u);
    ok &= radio_pbus(0u, 1u, 0x184u) & radio_pbus(1u, 1u, 0x189u) & radio_pbus(1u, 2u, rf) & radio_pbus(0u, 1u, GAIN_BASE | coarse);
    for (u32 k = 0u; k < 4u; ++k) ok &= radio_pbus(2u + (k & 1u), 1u + k / 2u, r->dc[k]);
    front_end(OFF);
    delay_us(1u);
    front_end(ON);
    delay_us(50u);
    return ok;
}

/* Every word of the capture stays 0 until the baseband has been switched on once. Its rising edge also takes over the width of the filter. */
int radio_filter(ebm_radio_t *r, u32 code)
{
    static const u8 regs[4] = { 4u, 5u, 12u, 13u };
    int ok = 1;
    put_bits(BASEBAND, 3u << 2 | 1u << 1, 1u << 28);
    clear_bits(FE_WIDTH, 0x3Fu << 16);
    for (u32 k = 0u; k < 4u; ++k) ok &= radio_ana_bits(0x67u, regs[k], 5u, 0u, code);
    delay_us(1u);
    set_bits(BASEBAND, 1u << 1);
    delay_us(100u);
    clear_bits(BASEBAND, 1u << 1); /* samples keep coming without it */
    r->priv[RADIO_FILTER] = code;
    return ok;
}

/* How large the chip's resistors and capacitors turned out. The circuit for that is part of the bias block here, so the transmitter's block needs no power. LIB */
static int measure_rc(u32 *rc)
{
    int ok = radio_ana_write(0x6Au, 6u, 0x02u) && radio_ana_write(0x6Au, 4u, 0xBCu) && radio_ana_bits(0x61u, 8u, 2u, 2u, 1u) &&
             radio_ana_bits(0x6Au, 4u, 0u, 0u, 1u) && radio_ana_bits(0x6Au, 4u, 3u, 3u, 0u) && radio_ana_bits(0x6Au, 4u, 3u, 3u, 1u);
    delay_us(100u);
    ok = radio_ana_read(0x6Au, 5u, rc) && ok;
    *rc &= 63u;
    ok = radio_ana_bits(0x61u, 8u, 2u, 2u, 0u) && ok;
    return radio_ana_bits(0x6Au, 4u, 0u, 0u, 0u) && ok;
}

/* ---- Oscillator ---- */

int radio_set_code(u32 code)
{
    return radio_ana_write(0x62u, 1u, code & 255u) && radio_ana_bits(0x62u, 2u, 4u, 4u, code >> 8);
}

i32 radio_comparator(void)
{
    u32 v;
    return radio_ana_read(0x62u, 12u, &v) ? (i32)(v >> 2 & 3u) : -1;
}

/* Tries all codes and takes the middle of the longest run of zeros. A chip whose comparator never reads 0 would still change from 1 to 2 at the right code. A code from
 * before would not do: on one of two boards, each start of the chip's own search could move the right one by up to 8, in the first seconds with power. */
static int search_code(ebm_radio_t *r)
{
    u32 run = 0u, longest = 0u, last = 0u, turn = 0u;
    i32 count = 0, most = 0;
    for (u32 c = 0u; c < CODES; ++c) {
        if (!radio_set_code(c)) return 0;
        delay_us(20u);
        const i32 v = radio_comparator();
        if (v < 0) return 0;
        run = v ? 0u : run + 1u;
        if (run > longest) { longest = run; last = c; }
        count += v == 1 ? 1 : v == 2 ? -1 : 0;
        if (count > most) { most = count; turn = c; }
    }
    if (longest < 2u) { longest = 1u; last = turn; }
    r->priv[RADIO_CODE_LOW] = last + 1u - longest;
    r->priv[RADIO_CODE_HIGH] = last;
    r->priv[RADIO_CODE] = last - longest / 2u;
    return radio_set_code(r->priv[RADIO_CODE]);
}

/* The two steps around bit 5 restart the chip's own search. On the ESP32-C6, bit 6 is the other way round. */
int radio_set_pll(ebm_radio_t *r, u32 word)
{
    u32 v = 0u, low = 0u, tries = 100u;
    int ok = radio_ana_bits(0x65u, 0u, 4u, 4u, 0u) && radio_ana_bits(0x62u, 11u, 6u, 6u, 0u) &&
             radio_ana_write(0x63u, 0u, 0x07u) && radio_ana_write(0x63u, 3u, word >> 16) && radio_ana_write(0x63u, 4u, word >> 8) &&
             radio_ana_write(0x63u, 5u, word) && radio_ana_write(0x63u, 0u, 0x17u) &&
             radio_ana_bits(0x62u, 0u, 6u, 6u, 1u) && radio_ana_bits(0x62u, 0u, 5u, 5u, 0u) && radio_ana_bits(0x62u, 0u, 5u, 5u, 1u) &&
             radio_ana_bits(0x62u, 0u, 6u, 6u, 0u);
    while (ok && !(v & 2u) && tries--) { delay_us(20u); ok = radio_ana_read(0x62u, 7u, &v); }
    delay_us(5u);
    ok = ok && radio_ana_read(0x62u, 5u, &low);
    r->priv[RADIO_CODE_CHIP] = ok && (v & 2u) ? low | (v & 4u) << 6 : 0xFFFFu;
    return ok && radio_ana_bits(0x62u, 11u, 6u, 6u, 1u) && search_code(r);
}

int radio_set_divider(u32 on)
{
    u32 v;
    return radio_ana_bits(0x65u, 0u, 4u, 4u, on) && radio_ana_read(0x65u, 0u, &v) && (v >> 4 & 1u) == on;
}

/* ---- Temperature and antenna ---- */

void radio_sensor(int on)
{
    const u32 range = 6u << 8 | 0x69u;
    if (!on) { clear_bits(TEMP_SENSOR, 1u << 24 | 3u << 22); return; }
    (void)analog_bus(1u << 24 | (analog_bus(range) | 15u) << 16 | range); /* -10 to 80 degrees */
    set_bits(SENSOR_CLOCK, 1u << 29);
    put_bits(TEMP_SENSOR, 1u << 24, 3u << 22);
    delay_us(500u);
}

/* wait = 0: asks for a reading, and takes it the next time. */
int radio_temperature(ebm_radio_t *r, int wait)
{
    const u32 t = cycles();
    if (!(RD(TEMP_SENSOR) & 1u << 24)) {
        set_bits(TEMP_SENSOR, 1u << 24);
        if (!wait) return EBM_RADIO_OK;
    }
    while (!(RD(TEMP_SENSOR) & 1u << 8)) {
        if (!wait) return EBM_RADIO_OK;
        if (cycles() - t > CPU_MHZ * 5000u) return EBM_RADIO_BUS;
    }
    r->temp_raw = RD(TEMP_SENSOR) & 255u;
    clear_bits(TEMP_SENSOR, 1u << 24);
    return radio_temp_now(r) < 100 * (r->temp_limit_c ? r->temp_limit_c : 65) ? EBM_RADIO_OK : EBM_RADIO_HOT;
}

/* Chips differ by many degrees. */
i32 radio_temp_now(const ebm_radio_t *r) { return radio_temp_c_x100(r->temp_raw, 0); }

int radio_antenna(const ebm_radio_t *r, u32 ant) { return r->board == EBM_RADIO_BOARD_UNKNOWN && !ant ? EBM_RADIO_OK : EBM_RADIO_UNSUPPORTED; }

/* ---- Power ---- */

/* The power first, whatever state the rest is in. */
void radio_power_off(ebm_radio_t *r)
{
    clear_bits(RTC_ANA_CONF, POWER_RECEIVE | POWER_TRIMS);
    if (r->priv[RADIO_POWERED]) {
        front_end(OFF);
        radio_capture_off();
        clear_bits(BASEBAND, 1u << 28 | 1u << 1);
    }
    r->priv[RADIO_POWERED] = 0u;
}

/* Base values of the analog part. LIB. Bias first, because without it the oscillator only works in the upper half of its range. */
static int base_values(void)
{
    static const u8 v[][3] = {
        { 0x6Au, 0u, 0xFCu }, { 0x6Au, 1u, 0x7Cu }, { 0x66u, 9u, 0xAEu }, { 0x66u, 10u, 0x01u },
        { 0x62u, 0u, 0xA8u }, { 0x62u, 3u, 0x7Fu }, { 0x62u, 4u, 0x3Fu }, { 0x62u, 8u, 0x00u }, { 0x62u, 9u, 0x02u }, { 0x62u, 10u, 0xF0u },
        { 0x63u, 1u, 0xF3u }, { 0x64u, 4u, 0x44u }, { 0x64u, 8u, 0x94u }, { 0x67u, 2u, 0x26u } };
    for (u32 k = 0u; k < sizeof v / sizeof *v; ++k) {
        u32 back;
        if (!radio_ana_write(v[k][0], v[k][1], v[k][2]) || !radio_ana_read(v[k][0], v[k][1], &back) || back != v[k][2]) return 0;
    }
    return radio_ana_bits(0x66u, 4u, 3u, 2u, 2u); /* 80 MHz for the converter */
}

int radio_power_on(ebm_radio_t *r)
{
    clear_bits(RTC_DIG_PWC, 1u << 17);
    delay_us(20u);
    WR(MODEM_CLOCKS, 0xFFFFFFFFu);
    set_bits(MODEM_RESET, RESET_BITS);
    delay_us(5u);
    clear_bits(MODEM_RESET, RESET_BITS);
    clear_bits(RTC_DIG_ISO, 1u << 28);
    delay_us(5u);

    /* The transmitter first, while nothing analog has power yet. */
    front_end(OFF);
    clear_bits(TONE_1, TONE_ON);
    clear_bits(TONE_2, TONE_ON);
    clear_bits(PBUS_MODE, 1u << 27 | PA_BITS);
    set_bits(PBUS, 1u);

    put_bits(ANA_ROUTE, 0x1FFFu << 4, 1u << 16 | 1u << 10); /* sensors and regulators stay where core/voltage.c wants them */
    set_bits(PLL_OWNER, 1u << 25);
    delay_us(100u);
    set_bits(RTC_ANA_CONF, POWER_RECEIVE);
    r->priv[RADIO_POWERED] = 1u;
    delay_us(10u);
    (void)pbus_all_off(); /* as soon as it may take words, and again once it certainly does */
    delay_us(200u);
    if (!pbus_all_off()) return EBM_RADIO_BUS;
    const int result = radio_tx_check(r);
    if (result != EBM_RADIO_OK) return result;

    if (!base_values()) return EBM_RADIO_BUS;
    set_bits(FE_RECEIVE, 3u << 25);
    if (!measure_rc(&r->priv[RADIO_RC])) return EBM_RADIO_BUS;
    put_bits(AGC_1, 255u << 16, 0x7Fu << 16); /* automatic gain off */
    set_bits(AGC_2, 1u << 7);
    set_bits(AGC_3, 1u << 0);
    /* 14 MHz wide, because nothing else holds back what lies beside the 16 MHz that the capture unit sees. The divisor is 9.5 for each MHz. LIB */
    r->priv[RADIO_FILTER] = radio_filter_code(r->priv[RADIO_RC], 133u, 63u);
    return radio_filter(r, r->priv[RADIO_FILTER]) ? EBM_RADIO_OK : EBM_RADIO_BUS;
}
