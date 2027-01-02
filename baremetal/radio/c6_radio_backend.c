/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. The registers behind ebm_radio.h on the ESP32-C6. Receive-only.
 *
 * Espressif publishes the registers for power, clocks and the internal bus, but not those of the radio itself. The values marked LIB below derive from analysis
 * of its library esp-phy-lib, commit cecd9b9, which is under Apache-2.0. So this file is under that licence only. The library is neither linked nor needed.
 * How the bus and the oscillator behave on a real chip was measured and published by simantic-dev (esp-open-radio, MIT). That the mixer also receives at other
 * multiples of a sixth of the PLL frequency was found by Konrad Beckmann. All of it came here through a hardware specification. The code is our own.
 *
 * The analog part is switched through a port of its own, the PBUS. It takes a word only on a strobe. Before the first one its contents are undefined, and the
 * power of the transmitter is among them. So the driver takes that port first of all, switches everything off, and never lets go of it. */
#include "radio_internal.h"

#define MODEM_BUS     0x60096108u /* [0] clock, [1] reset */
#define GATE_CODE     0x600B000Cu /* [31:30] 2: the modem is active */
#define BB_I2C_POWER  0x600B00CCu /* [28] */
#define GATE_APPLY    0x600B00D0u /* [28] */
#define GATE_MODEM    0x600B00DCu /* [31] */
#define RF_POWER      0x600B0154u /* [31] PLL, [30] clock generator, [29] receive chain and PBUS, [28] trim registers of the transmitter, [27] sensors, [26] their reset
                                   * released */
#define CLOCKS_0      0x600A9804u /* [31] capture unit, [21] its selector */
#define GATES_HIGH    0x600A980Cu
#define MODEM_RESET   0x600A9810u /* [8] baseband, [14] front end, [31] capture unit. The three MACs: [10] Wi-Fi, [16] Bluetooth, [24] 802.15.4 */
#define CLOCKS_1      0x600A9814u /* [18:0] front end and baseband */
#define BASEBAND      0x600A981Cu /* [28] and [1] on, [3:2] width */
#define BUS_SOURCE    0x600AF010u /* [0] the internal bus runs from 160 MHz */
#define BUS_CLOCK     0x600AF018u /* [2] */
#define BUS_FORCE     0x600AF01Cu /* [2]. Without it, the bus reads zero */
#define GATES_LOW     0x600AF020u
#define BUS_RESET     0x600AF024u /* [2] */
#define ANA_BUS       0x600AF804u /* block | register << 8 | data << 16, [24] write, [25] busy */
#define ANA_SELECT    0x600AF81Cu /* [23:0], one per block: 0 addresses it */
#define ANA_ROUTE     0x600AF820u /* [12:8]: 1 makes one of five blocks listen to the other bus, at 0x600AF800 */
#define HOPPING       0x600A00C0u /* [26] the chip's own hopping keeps off the PLL. LIB */
#define FE_GAIN       0x600A0410u /* LIB, like the next four */
#define TONE_ROUTE    0x600A0414u /* [1:0] 3: no test tone gets to the transmitter */
#define FE_WORD_1     0x600A044Cu
#define FE_WORD_2     0x600A0468u
#define FE_WORD_3     0x600A046Cu
#define TONE_1        0x600A0420u /* [18] test tone */
#define TONE_2        0x600A0424u
#define FE_WIDTH      0x600A0900u /* [21:16] */
#define PBUS          0x600A0904u /* [0] software has it, [1] strobe, [5:2] group, [14:6] value, [16:15] index */
#define PBUS_MODE     0x600A090Cu /* [27] hardware drives it. [4] and [2] belong to the power amplifier */
#define FE_SWITCH     0x600A0910u /* each 2 bits: [9:8] receiver, [11:10] transmitter, [15:14] and [17:16] their clocks. [31] the PBUS is busy */
#define PBUS_BACK_1   0x600A0914u /* and [20] LIB */
#define PBUS_BACK_2   0x600A0918u
#define PBUS_BACK_3   0x600A091Cu
#define PBUS_BACK_4   0x600A0920u
#define PBUS_BACK_5   0x600A0924u
#define AGC           0x600A7030u /* [29] automatic gain off */
#define SENSOR_BUS    0x60096080u /* [0] and [2] clocks, [1] and [3] resets of the converter that the sensor belongs to */
#define SENSOR_CLOCK  0x60096088u /* [22] on, [20] from the crystal, [23] reset */
#define TEMP_SENSOR   0x6000E058u /* [7:0] reading, [22] power */
#define TEMP_SENSOR_2 0x6000E05Cu
#define TEMP_FUSE     0x600B086Cu /* [7:0] tenths of a degree, [8] sign */
#define PAD_3         0x60090010u
#define PAD_14        0x6009003Cu
#define PIN_SET       0x60091008u
#define PIN_CLEAR     0x6009100Cu
#define PIN_ON        0x60091024u
#define PIN_OFF       0x60091028u
#define PIN_3         0x60091560u
#define PIN_14        0x6009158Cu

#define POWER_RECEIVE (7u << 29)
#define POWER_TRIMS   (1u << 28)
#define TONE_ON       (1u << 18)
#define PA_BITS       (1u << 4 | 1u << 2)
#define MACS          (1u << 10 | 1u << 16 | 1u << 24)
#define CODES         384u /* of the capacitor */

enum { OFF = 2, ON = 3 }; /* in FE_SWITCH. 0 leaves it to the hardware, so the transmitter never gets that */

#define MAIN      EBM_RADIO_FUNDAMENTAL
#define HARMONIC  EBM_RADIO_HARMONIC
#define INVERTED  EBM_RADIO_INVERTED
#define DIVIDED   EBM_RADIO_LO_DIV_5_6
#define ASK       EBM_RADIO_ON_REQUEST
static const ebm_radio_band_t bands[] = {
    { 358000000ull,  488000000ull,  1,   HARMONIC | DIVIDED, 2u, 4u },
    { 717000000ull,  977000000ull,  -2,  HARMONIC | INVERTED, 2u, 4u },
    { 1075000000ull, 1465000000ull, -3,  HARMONIC | INVERTED | DIVIDED, 2u, 1u },
    { 1780000000ull, 2150000000ull, 5,   MAIN | DIVIDED, 4u, 4u },
    { 2150000000ull, 2930000000ull, 6,   MAIN, 4u, 4u },
    { 2930000000ull, 3418000000ull, -7,  HARMONIC | INVERTED | DIVIDED, 2u, 2u },
    { 3225000000ull, 4395000000ull, 9,   HARMONIC | DIVIDED | ASK, 0u, 0u },
    { 3583000000ull, 4883000000ull, -10, HARMONIC | INVERTED | ASK, 0u, 0u },
    { 4883000000ull, 5372000000ull, -11, HARMONIC | INVERTED | DIVIDED, 1u, 4u },
    { 4658000000ull, 6348000000ull, 13,  HARMONIC | DIVIDED | ASK, 0u, 0u },
    { 5017000000ull, 6837000000ull, 14,  HARMONIC | ASK, 0u, 0u },
    { 5372000000ull, 7325000000ull, -15, HARMONIC | INVERTED | DIVIDED, 2u, 4u },
};
/* This chip adds 1 to the word. In every recording, the crystal's line lay one step of 114 Hz beside where the word alone would put it. */
const radio_synth_t radio_synth = { 60000000u, 19u, 1u, 2140000000u, 2930500000u, 2150000000u, 2886000000u, 3551u, 426u, bands, sizeof bands / sizeof *bands };

int ebm_radio_caps(ebm_radio_caps_t *out)
{
    static const ebm_radio_format_t streams[] = { { 250000u, 8u }, { 500000u, 4u } };
    static const ebm_radio_format_t bursts[] = { { 16000000u, 4u }, { 8000000u, 4u }, { 5333333u, 4u },
                                                 { 80000000u, 10u }, { 40000000u, 10u }, { 26666667u, 10u }, { 16000000u, 10u } };
    if (!out) return EBM_RADIO_RANGE;
    out->chip = "ESP32-C6";
    out->rx_only = 1u;
    out->modes = EBM_RADIO_CONTINUOUS | EBM_RADIO_BURST | EBM_RADIO_ANT_SWITCH | EBM_RADIO_HARMONICS;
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
    put_bits(FE_SWITCH, 0x3CF00u, (u32)OFF << 16 | (u32)ON << 14 | (u32)OFF << 10 | receiver << 8);
}

u32 radio_tx_failed(void)
{
    const u32 s = RD(FE_SWITCH), base = RD(PBUS_BACK_1) >> 9 & 511u;
    u32 bad = 0u;
    if ((s >> 10 & 3u) != OFF) bad |= 1u << 0;
    if ((s >> 16 & 3u) != OFF) bad |= 1u << 1;
    if (RD(PBUS_BACK_4) & 511u) bad |= 1u << 2;
    if (RD(PBUS_BACK_5) >> 9 & 511u) bad |= 1u << 3;
    if (base && base != 0x189u) bad |= 1u << 4;
    if (RD(PBUS_MODE) & PA_BITS) bad |= 1u << 5;
    if (((RD(TONE_1) | RD(TONE_2)) & TONE_ON) || (RD(TONE_ROUTE) & 3u) != 3u) bad |= 1u << 6;
    /* That no register of a MAC is ever written is a condition of the finished image: tools/radio_tx_audit.py. Here they are also held in reset. */
    if ((RD(MODEM_RESET) & MACS) != MACS) bad |= 1u << 7;
    if (RD(RF_POWER) & POWER_TRIMS) bad |= 1u << 8;
    return bad;
}

/* ---- Internal bus to the analog registers ---- */

/* One bit for each register that may be written, from 0 on. All others can stop the chip, its supplies or its USB link, or nobody knows what they do. Nothing in
 * block 0x6B, the trims of the transmitter. */
static int may_write(u32 block, u32 reg, u32 value)
{
    static const u32 regs[10] = { 1u << 8, 0x18817u, 0x79u, 0u, 0u, 1u << 4, 0xFFF0F0F4u, 0u, 1u << 6, 3u }; /* 0x61 to 0x6A */
    if (block < 0x61u || block > 0x6Au || reg > 31u || !(regs[block - 0x61u] >> reg & 1u)) return 0;
    return block != 0x61u || (value & 2u); /* without this bit, the chip stops */
}

static int bus_idle(void)
{
    const u32 t = cycles();
    while (RD(ANA_BUS) & 1u << 25)
        if (cycles() - t > CPU_MHZ * 1000u) { /* it hangs, and only a reset of the bus helps */
            set_bits(BUS_SOURCE, 1u);
            set_bits(BUS_RESET, 1u << 2);
            clear_bits(BUS_RESET, 1u << 2);
            return 0;
        }
    return 1;
}

static int transfer(u32 block, u32 request)
{
    static const u8 select[10] = { 8u, 5u, 4u, 0u, 0u, 7u, 2u, 0u, 9u, 6u }; /* 0x61 to 0x6A */
    if (block < 0x61u || block > 0x6Au || !select[block - 0x61u]) return 0;
    WR(ANA_SELECT, 0xFFFFFFu & ~(1u << select[block - 0x61u]));
    if (!bus_idle()) return 0;
    WR(ANA_BUS, request | block);
    return bus_idle();
}

int radio_ana_read(u32 block, u32 reg, u32 *value)
{
    if (!transfer(block, reg << 8)) { *value = 0u; return 0; }
    *value = RD(ANA_BUS) >> 16 & 255u;
    return 1;
}

int radio_ana_write(u32 block, u32 reg, u32 value)
{
    return may_write(block, reg, value) && transfer(block, 1u << 24 | (value & 255u) << 16 | reg << 8);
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
    case 1u:  return RD(PBUS_BACK_4) >> 18 & 511u; /* (0,1) */
    case 2u:  return RD(PBUS_BACK_4) >> 9 & 511u;  /* (0,2) */
    case 5u:  return RD(PBUS_BACK_1) >> 9 & 511u;  /* (1,1) */
    case 6u:  return RD(PBUS_BACK_1) & 511u;       /* (1,2) */
    case 9u:  return RD(PBUS_BACK_2) & 511u;       /* (2,1) */
    case 10u: return RD(PBUS_BACK_3) >> 18 & 511u; /* (2,2) */
    case 13u: return RD(PBUS_BACK_3) >> 9 & 511u;  /* (3,1) */
    case 14u: return RD(PBUS_BACK_3) & 511u;       /* (3,2) */
    case 17u: return RD(PBUS_BACK_4) & 511u;       /* (4,1) */
    case 18u: return RD(PBUS_BACK_5) >> 18 & 511u; /* (4,2) */
    case 21u: return RD(PBUS_BACK_5) >> 9 & 511u;  /* (5,1) */
    default:  return 0xFFFFu;
    }
}

/* (4,1) and group 5 are the power of the transmitter and get nothing but 0. (4,2) is 1 while receiving. (1,1) has one value for receiving and one for
 * transmitting. */
int radio_pbus(u32 group, u32 index, u32 value)
{
    if (group > 5u || index - 1u > 1u || value > 511u) return 0;
    if ((group >= 4u && value > (group == 4u && index == 2u ? 1u : 0u)) || (group == 1u && index == 1u && value && value != 0x189u)) return 0;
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
    int ok = radio_pbus(4u, 1u, 0u) & radio_pbus(4u, 2u, 1u) & radio_pbus(5u, 1u, 0u);
    ok &= radio_pbus(0u, 1u, GAIN_BASE | coarse) & radio_pbus(0u, 2u, 0x0BFu) & radio_pbus(1u, 1u, 0x189u) & radio_pbus(1u, 2u, rf);
    for (u32 k = 0u; k < 4u; ++k) ok &= radio_pbus(2u + (k & 1u), 1u + k / 2u, r->dc[k]);
    front_end(OFF);
    delay_us(1u);
    front_end(ON); /* it stays forced on: no MAC is running that could open it */
    delay_us(50u);
    return ok;
}

/* On the ESP32-S3, every word of the capture stays 0 until the baseband has been switched on once, and its rising edge takes over the width of the filter. */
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
    r->priv[RADIO_FILTER] = code;
    return ok;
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

static i32 try_code(u32 code)
{
    if (!radio_set_code(code)) return -1;
    delay_us(5u);
    return radio_comparator();
}

/* From the code where the curve of the oscillator says it should be, goes where the comparator points. Where it reads 0, the loop holds. That range is only about 4
 * codes wide. The chip's own search can be 30 codes off, and only tells where it ended. */
static int follow(ebm_radio_t *r, u32 code)
{
    (void)try_code(code);
    delay_us(50u);
    i32 v = radio_comparator();
    for (const i32 first = v; v == first && v > 0;) {
        const u32 to = v == 1 ? code + 1u : code - 1u;
        if (to >= CODES) break; /* an end of the bank */
        v = try_code(code = to);
    }
    u32 low = code, high = code;
    for (i32 w = v; w == 0 && low && high - low < 40u;) if ((w = try_code(low - 1u)) == 0) --low;
    for (i32 w = v; w == 0 && high + 1u < CODES && high - low < 40u;) if ((w = try_code(high + 1u)) == 0) ++high;
    r->priv[RADIO_CODE_LOW] = low;
    r->priv[RADIO_CODE_HIGH] = high;
    r->priv[RADIO_CODE] = (low + high + 1u) / 2u;
    return v >= 0 && radio_set_code(r->priv[RADIO_CODE]);
}

/* The two steps around bit 5 restart the chip's own search. On the ESP32-S3, bit 6 is the other way round. */
int radio_set_pll(ebm_radio_t *r, u32 word)
{
    u32 v = 0u, low = 0u, tries = 100u;
    int ok = radio_ana_bits(0x62u, 16u, 3u, 3u, 0u) && radio_ana_bits(0x62u, 11u, 6u, 6u, 0u) && /* with the divider on, no code holds the lock */
             radio_ana_bits(0x63u, 0u, 3u, 3u, 0u) && radio_ana_write(0x63u, 3u, word >> 19) && radio_ana_write(0x63u, 4u, word >> 11) &&
             radio_ana_write(0x63u, 5u, word >> 3) && radio_ana_bits(0x63u, 6u, 2u, 0u, word & 7u) && radio_ana_bits(0x63u, 0u, 3u, 3u, 1u) &&
             radio_ana_bits(0x62u, 0u, 6u, 6u, 0u) && radio_ana_bits(0x62u, 0u, 5u, 5u, 0u) && radio_ana_bits(0x62u, 0u, 5u, 5u, 1u) &&
             radio_ana_bits(0x62u, 0u, 6u, 6u, 1u);
    while (ok && !(v & 2u) && tries--) { delay_us(20u); ok = radio_ana_read(0x62u, 7u, &v); }
    ok = ok && radio_ana_read(0x62u, 5u, &low);
    r->priv[RADIO_CODE_CHIP] = ok && (v & 2u) ? low | (v & 4u) << 6 : 0xFFFFu;
    return ok && radio_ana_bits(0x62u, 11u, 6u, 6u, 1u) &&
           follow(r, radio_expected_code(&radio_synth, radio_div(radio_word_hz(&radio_synth, word, 6), 1000u)));
}

int radio_set_divider(u32 on)
{
    u32 v;
    return radio_ana_bits(0x62u, 16u, 3u, 0u, on << 3 | 7u) && radio_ana_read(0x62u, 16u, &v) && (v >> 3 & 1u) == on;
}

/* Once after each power-up: the chip measures, and the result goes back in. LIB */
static int trim_charge_pump(u32 *code)
{
    u32 v = 0u, tries = 100u;
    int ok = radio_ana_bits(0x62u, 15u, 6u, 6u, 0u) && radio_ana_bits(0x62u, 15u, 5u, 5u, 0u) && radio_ana_bits(0x62u, 15u, 5u, 5u, 1u);
    while (ok && !(v & 128u) && tries--) { delay_us(20u); ok = radio_ana_read(0x62u, 14u, &v); }
    *code = v & 128u ? radio_charge_pump_code(v & 31u) : 0xFFFFu;
    return ok && (v & 128u) && radio_ana_bits(0x62u, 15u, 4u, 0u, *code) && radio_ana_bits(0x62u, 15u, 6u, 6u, 1u);
}

/* ---- Temperature and antenna ---- */

void radio_sensor(int on)
{
    if (!on) { clear_bits(TEMP_SENSOR, 1u << 22); return; }
    set_bits(BUS_CLOCK, 1u << 2);
    set_bits(BUS_FORCE, 1u << 2);
    clear_bits(ANA_ROUTE, 31u << 8); /* all blocks on one bus. c6/boot.c looks here before it talks to any */
    clear_bits(RF_POWER, 3u << 26);
    delay_us(2u);
    set_bits(RF_POWER, 1u << 27); /* power first, then the reset. In any other order the sensor comes up with random settings */
    delay_us(2u);
    set_bits(RF_POWER, 1u << 26);
    put_bits(SENSOR_BUS, 15u, 5u);
    WR(SENSOR_CLOCK, 1u << 23 | 1u << 22 | 1u << 20);
    WR(SENSOR_CLOCK, 1u << 22 | 1u << 20);
    (void)radio_ana_bits(0x69u, 6u, 3u, 0u, 15u); /* -10 to 80 degrees */
    set_bits(TEMP_SENSOR_2, 1u << 15);
    set_bits(TEMP_SENSOR, 1u << 22);
    delay_us(500u);
}

int radio_temperature(ebm_radio_t *r, int wait)
{
    (void)wait; /* it measures all the time */
    r->temp_raw = RD(TEMP_SENSOR) & 255u;
    return radio_temp_now(r) < 100 * (r->temp_limit_c ? r->temp_limit_c : 65) ? EBM_RADIO_OK : EBM_RADIO_HOT;
}

/* The factory stores how far each chip is off. */
i32 radio_temp_now(const ebm_radio_t *r)
{
    const u32 fuse = RD(TEMP_FUSE);
    const i32 off = 10 * (i32)(fuse & 255u);
    return radio_temp_c_x100(r->temp_raw, 0) + (fuse & 256u ? off : -off);
}

/* The switch of the XIAO ESP32-C6: GPIO3 low gives it power, and GPIO14 selects. Other boards use these pins for something else, and on the XIAO ESP32-C5 GPIO14 is a
 * USB line. */
int radio_antenna(const ebm_radio_t *r, u32 ant)
{
    if (r->board == EBM_RADIO_BOARD_UNKNOWN && !ant) return EBM_RADIO_OK;
    if (r->board != EBM_RADIO_BOARD_XIAO_C6) return EBM_RADIO_UNSUPPORTED;
    if (ant > 2u) return EBM_RADIO_RANGE;
    if (ant == 2u) {
        WR(PIN_OFF, 1u << 14 | 1u << 3);
        WR(PAD_3, 1u << 12); /* no pulls either */
        WR(PAD_14, 1u << 12);
        return EBM_RADIO_OK;
    }
    WR(PAD_3, 1u << 12 | 2u << 10);
    WR(PAD_14, 1u << 12 | 2u << 10);
    WR(PIN_3, 1u << 9 | 128u); /* plain output */
    WR(PIN_14, 1u << 9 | 128u);
    WR(PIN_CLEAR, 1u << 3 | (ant ? 0u : 1u << 14));
    WR(PIN_SET, ant ? 1u << 14 : 0u);
    WR(PIN_ON, 1u << 14 | 1u << 3);
    return EBM_RADIO_OK;
}

/* ---- Power ---- */

/* The power first, whatever state the rest is in. */
void radio_power_off(ebm_radio_t *r)
{
    clear_bits(RF_POWER, POWER_RECEIVE | POWER_TRIMS);
    if (r->priv[RADIO_POWERED]) {
        front_end(OFF);
        radio_capture_off();
        clear_bits(BASEBAND, 1u << 28 | 1u << 1);
        (void)radio_ana_write(0x6Au, 0u, 0x77u);
        (void)radio_ana_write(0x6Au, 1u, 0x77u);
    }
    if (r->board == EBM_RADIO_BOARD_XIAO_C6) (void)radio_antenna(r, 2u);
    r->priv[RADIO_POWERED] = 0u;
}

/* LIB */
static int base_value(u32 block, u32 reg, u32 value)
{
    u32 back;
    return radio_ana_write(block, reg, value) && radio_ana_read(block, reg, &back) && back == value;
}

int radio_power_on(ebm_radio_t *r)
{
    const u32 parts = 1u << 31 | 1u << 14 | 1u << 8;
    put_bits(MODEM_BUS, 3u, 1u);
    set_bits(GATES_HIGH, 0xFFFFFF00u);
    set_bits(GATES_LOW, 0xFFFF0000u);
    put_bits(GATE_CODE, 3u << 30, 2u << 30);
    WR(GATE_MODEM, 1u << 31);
    WR(GATE_APPLY, 1u << 28);
    set_bits(CLOCKS_1, 0x7FFFFu);
    set_bits(CLOCKS_0, 1u << 31 | 1u << 21);
    set_bits(BUS_SOURCE, 1u);
    set_bits(MODEM_RESET, parts | MACS);
    delay_us(5u);
    clear_bits(MODEM_RESET, parts); /* the MACs stay in reset */
    delay_us(5u);

    /* The transmitter first, while nothing analog has power yet. */
    front_end(OFF);
    clear_bits(TONE_1, TONE_ON);
    clear_bits(TONE_2, TONE_ON);
    set_bits(TONE_ROUTE, 3u);
    clear_bits(PBUS_MODE, 1u << 27 | PA_BITS);
    set_bits(PBUS, 1u);
    set_bits(HOPPING, 1u << 26);
    if (!base_value(0x6Au, 0u, 0xCFu) || !radio_ana_bits(0x6Au, 1u, 3u, 0u, 0xCu)) return EBM_RADIO_BUS;

    delay_us(100u);
    set_bits(RF_POWER, POWER_RECEIVE);
    WR(BB_I2C_POWER, 1u << 28);
    r->priv[RADIO_POWERED] = 1u;
    delay_us(10u);
    (void)pbus_all_off(); /* as soon as it may take words, and again once it certainly does */
    delay_us(200u);
    if (!pbus_all_off()) return EBM_RADIO_BUS;
    const int result = radio_tx_check(r);
    if (result != EBM_RADIO_OK) return result;

    if (!radio_ana_bits(0x66u, 4u, 3u, 2u, 2u)) return EBM_RADIO_BUS; /* 80 MHz for the converter */
    clear_bits(FE_WORD_3, 1u << 29);
    set_bits(PBUS_BACK_1, 1u << 20);
    put_bits(FE_WORD_1, 1u << 27 | 1u << 25 | 1u << 22, 1u << 27 | 1u << 25);
    clear_bits(FE_WORD_2, 1u << 11 | 1u << 8);
    put_bits(FE_GAIN, 255u << 24, 0xA0u << 24);
    set_bits(TONE_ROUTE, 1u << 2 | 3u);

    if (!base_value(0x62u, 0u, 0x68u) || !base_value(0x62u, 4u, 0x28u) || !base_value(0x62u, 11u, 0x44u) || !base_value(0x67u, 2u, 0x26u))
        return EBM_RADIO_BUS;
    if (!trim_charge_pump(&r->priv[RADIO_PUMP])) return EBM_RADIO_BUS;
    set_bits(AGC, 1u << 29);
    /* 11 to 14 MHz wide, depending on the chip. Nothing else holds back what lies beside the 16 MHz that the capture unit sees. */
    r->priv[RADIO_FILTER] = 48u;
    return radio_filter(r, 48u) ? EBM_RADIO_OK : EBM_RADIO_BUS;
}
