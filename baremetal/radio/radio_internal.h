/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. What the parts of the radio driver for ESP32-S3 and ESP32-C6 share, and what bench firmware needs to look inside. Programs need only ebm_radio.h.
 *
 *   radio_math.c         which PLL frequency, which codes. No registers
 *   radio_core.c         ebm_radio_open(), ebm_radio_tune() and so on, the same for both chips
 *   s3_radio_backend.c   the registers of the ESP32-S3
 *   c6_radio_backend.c   the registers of the ESP32-C6
 *   radio_capture.c      raw samples
 *   radio_stream.c       what programs get of them: streams and bursts */
#ifndef EBM_RADIO_INTERNAL_H
#define EBM_RADIO_INTERNAL_H

#include "ebm_radio.h"

/* ---- Registers ----
 * Every address is a constant where it is used, and these are always inlined. So tools/radio_tx_audit.py can read off the finished image which registers it
 * writes. On a PC, the test plays the chip. */
#if defined(EBM_HOST)
u32 radio_host_read(u32 address);
void radio_host_write(u32 address, u32 value);
#define RD(a)    radio_host_read(a)
#define WR(a, v) radio_host_write((a), (v))
u32 cycles(void);
void delay_us(u32 us);
u32 analog_bus(u32 request);
#else
#define RD(a)    (*(volatile u32 *)(a))
#define WR(a, v) (*(volatile u32 *)(a) = (v))
#endif
#define RADIO_INLINE static inline __attribute__((always_inline, unused))
RADIO_INLINE void set_bits(u32 a, u32 mask) { WR(a, RD(a) | mask); }
RADIO_INLINE void clear_bits(u32 a, u32 mask) { WR(a, RD(a) & ~mask); }
RADIO_INLINE void put_bits(u32 a, u32 mask, u32 value) { WR(a, (RD(a) & ~mask) | value); }

/* ---- radio_math.c ---- */

#define RADIO_IF_HZ    4000000 /* a quarter of the lowest capture rate: bringing a signal from there to 0 Hz needs no multiplication */
#define RADIO_GAIN_MAX 79u
#define RADIO_GAIN_START 57u       /* the first amplifier at its maximum, and little behind it */
#define RADIO_RING     16384u      /* words of the capture ring, 64 KiB */
#define RADIO_MARKER   0xF0C30F5Au /* the capture unit never writes this. In ORDER_PLAIN, bits 31:28 of its words are 0. In ORDER_SPREAD, bits 15:8 and 23:16 are
                                    * the same byte */

/* The PLL of S3 or C6, and what its mixer can do with it. */
typedef struct {
    u32 unit_hz, bits, plus;         /* PLL = unit * (32 + (word + plus) / 2^bits) */
    u64 pll_min_hz, pll_max_hz;      /* the driver tries these */
    u64 sure_min_hz, sure_max_hz;    /* and here a lock can be read */
    u32 curve_a, curve_b;            /* capacitor code = a * (1000 MHz / PLL)^2 - b */
    const ebm_radio_band_t *band;
    u32 bands;
} radio_synth_t;

typedef struct { i32 product; u32 word; u64 lo_hz, pll_hz, main_hz; i32 if_hz; u32 flags, tier, tier_elsewhere; } radio_plan_t;

u32  radio_div(u64 n, u32 d);
u32  radio_word(const radio_synth_t *s, u64 lo_hz, i32 product, int nearest);
u64  radio_word_hz(const radio_synth_t *s, u32 word, i32 product);
u32  radio_expected_code(const radio_synth_t *s, u32 pll_khz);
int  radio_plan(const radio_synth_t *s, u64 rf_hz, i32 lo_offset_hz, i32 product, radio_plan_t *p);
void radio_gain_words(u32 index, u32 *coarse, u32 *rf);
i32  radio_gain_index(u32 coarse, u32 rf);
u32  radio_filter_code(u32 rc, u32 divisor, u32 most);
u32  radio_charge_pump_code(u32 measured);
i32  radio_temp_c_x100(u32 raw, i32 range);
u32  radio_first(const volatile u32 *ring, u32 from, u32 count, int marker);

/* ---- State ---- */

enum { RADIO_CLOSED, RADIO_OPEN, RADIO_TUNED, RADIO_STREAMING, RADIO_DEAD }; /* ebm_radio_t.state. Dead: an error took the power away */

/* ebm_radio_t.priv. RADIO_AGAIN: how often radio_null_dc() had to begin again since ebm_radio_open() */
enum { RADIO_RC, RADIO_PUMP, RADIO_FILTER, RADIO_DIVIDER, RADIO_CODE, RADIO_CODE_LOW, RADIO_CODE_HIGH, RADIO_CODE_CHIP, RADIO_POWERED, RADIO_AGAIN };

/* ---- The transmitter is off: nine conditions, one bit each ----
 * 1 path, 2 clock (feeds the DAC), 3 and 4 both power groups, 5 baseband group, 6 bits of the power amplifier, 7 test tones, 8 no frame can be sent, 9 supply of
 * the trim registers. radio_tx_failed() reads them and returns bit n - 1 for each that does not hold. radio_tx_check() counts as well, and takes the power away
 * after a failure. */
u32 radio_tx_failed(void);
int radio_tx_check(ebm_radio_t *r);
int radio_dead(ebm_radio_t *r, int why); /* takes the power away and returns why */

/* ---- What a chip has to bring ----
 * Bits are msb down to lsb. Writes that could hurt the chip or switch a part of the transmitter on are refused. Those that return int return 0 if something went
 * wrong. */
extern const radio_synth_t radio_synth;
int  radio_ana_read(u32 block, u32 reg, u32 *value);
int  radio_ana_write(u32 block, u32 reg, u32 value);
int  radio_ana_bits(u32 block, u32 reg, u32 msb, u32 lsb, u32 value);
int  radio_pbus(u32 group, u32 index, u32 value);
u32  radio_pbus_read(u32 group, u32 index);       /* 0xFFFF if nobody knows where this word can be read back */
int  radio_antenna(const ebm_radio_t *r, u32 ant); /* EBM_RADIO_... */
void radio_sensor(int on);
int  radio_temperature(ebm_radio_t *r, int wait); /* updates temp_raw. EBM_RADIO_OK, _HOT or _BUS. With wait = 0 it may be that of the last call */
i32  radio_temp_now(const ebm_radio_t *r);        /* temp_raw in 1/100 degree */
int  radio_power_on(ebm_radio_t *r);              /* EBM_RADIO_... */
void radio_power_off(ebm_radio_t *r);
int  radio_receiver(ebm_radio_t *r, int on);
int  radio_filter(ebm_radio_t *r, u32 code);      /* width of the analog filter */
int  radio_set_pll(ebm_radio_t *r, u32 word);     /* with the divider off. Finds the capacitor code, and both ends of the range that holds the lock */
int  radio_set_code(u32 code);
i32  radio_comparator(void);                      /* 1: needs more capacitance, 2: less, 0: neither. Negative: no answer */
int  radio_set_divider(u32 on);

/* ---- Capture unit ---- */
#if defined(S3)
/* CAPTURE and CAPTURE_ORDER are the only registers that this driver writes in the pages of the Wi-Fi MAC. */
#define CAPTURE        0x60033D5Cu /* [14:0] words, [16:15] rate, [17] with [14]: ring, [18] done, [19] trigger, [31] on */
#define CAPTURE_AT     0x60033D60u
#define CAPTURE_ORDER  0x60033D90u /* which byte of a sample goes where */
#define CAPTURE_OWNER  0x600C101Cu /* SENSITIVE_INTERNAL_SRAM_USAGE_3: which 64 KiB belong to the unit */
#define OWNER_MASK     0xFu
#define OWNER_BANK(k)  (2u << (k))
#define BANK_BASE(k)   (0x3FCC0000u + 0x10000u * (k))
#define RATE_80        (0u << 15)
#define RATE_40        (1u << 15)
#define RATE_16        (2u << 15)
#define TIMER          0x60023000u /* SYSTIMER, 16 MHz. [30] and [31] on */
#define TICK_CYCLES    15u         /* CPU cycles in 1/16 us */
#define GAIN_BASE      0x180u      /* added to the coarse gain */
#elif defined(C6)
#define CAPTURE        0x600A9004u /* the same fields. The rates have other numbers */
#define CAPTURE_AT     0x600A9008u /* and [18:15]: what triggers. 15 is the trigger bit. All others are events of the modem, and some belong to a transmission */
#define CAPTURE_ORDER  0x600A9014u
#define CAPTURE_OWNER  0x60095004u /* HP_SYSTEM_SRAM_USAGE_CONF: which 128 KiB belong to the unit. It fills their lower half */
#define OWNER_MASK     0x10F00u
#define OWNER_BANK(k)  (256u << (radio_first_block + (k)))
#define BANK_BASE(k)   (0x40800000u + 0x20000u * (radio_first_block + (k)))
#define RATE_80        (0u << 15)
#define RATE_40        (1u << 15)
#define RATE_27        (2u << 15)
#define RATE_16        (3u << 15)
#define TIMER          0x6000A000u
#define TICK_CYCLES    10u
#define GAIN_BASE      0x40u
extern u32 radio_first_block;      /* 1 or 2: of the two blocks for the capture unit, the first ones behind the program */
#endif
#define CAPTURE_RING   (1u << 17 | RADIO_RING)
#define CAPTURE_DONE   (1u << 18)
#define ORDER_PLAIN    0xC2040u    /* bytes 0, 1, 2, 3: I in bits 9:0, Q in bits 19:10, gain index in bits 27:20 */
#define ORDER_SPREAD   0x81040u    /* bytes 0, 1, 1, 2: I in bits 9:0, Q in bits 27:18. One AND then leaves room to add up many samples in one word */

#if defined(S3) || defined(C6)
#if defined(EBM_HOST)
volatile u32 *radio_host_bank(u32 base);
#define BANK(k) radio_host_bank(BANK_BASE(k))
#else
#define BANK(k) ((volatile u32 *)BANK_BASE(k))
#endif

typedef struct {
    i32 dc_i, dc_q;        /* mean, in 1/16 of a step of the converter */
    u32 power_i, power_q;  /* mean square without the DC, in 1/16 */
    i32 cross;             /* mean of I * Q without the DC, in 1/16 */
    i32 peak;              /* largest |I| or |Q| */
    u32 zeros, markers;    /* words that are 0, or were never written */
} radio_level_t;

/* One capture of n words, at most a ring, into bank k. when: its time, as in radio_now(), if it is not 0. EBM_RADIO_OK, or EBM_RADIO_NO_DATA if it did not complete. */
int  radio_snapshot(u32 k, u32 n, u32 rate, u32 order, u64 when);
void radio_level(const volatile u32 *at, u32 n, radio_level_t *out); /* of ORDER_PLAIN. n is at most a ring */
int  radio_null_dc(ebm_radio_t *r);                     /* for the gain and frequency that are set. 5 ms, or up to 20 next to a strong transmitter */
void radio_capture_on(u32 k, u32 config, u32 order, u64 when); /* config: words, or CAPTURE_RING, with a rate. Stops what was running */
void radio_capture_off(void);
int  radio_memory(void);                                /* are program and stack out of the way? */
void radio_timer_on(void);
u64  radio_now(void);                                  /* 1/16 us */

/* The ring at 16 MS/s. The unit fills one bank while the CPU reads the other, and every 12288 samples they change. Samples count from the start of the ring, and
 * sample n lies at n % RADIO_RING. */
typedef struct {
    u64 zero;                       /* time of sample 0, also of a single capture */
    u64 begin, end;                 /* can be read now, in BANK(bank ^ 1) */
    u64 due, slot, expected;        /* next change, last one, and where the unit has to have gone on */
    u32 bank;                       /* belongs to the unit */
    u32 turns, breaks, late, restarts; /* changes of the bank, those with samples missing or doubled, those that came late, and times when the ring had to begin again: because
                                     * the CPU came too late, or because the unit was not where it should be by the clock */
    u32 reach_min, reach_max;       /* how many samples after its time a change took effect. If the unit ever left out samples, it would be there too late */
    u32 spare_min;                  /* shortest time that the CPU had to wait for a change, in samples */
} radio_ring_t;
extern radio_ring_t radio_ring;
int radio_ring_start(ebm_radio_t *r, u32 order);
int radio_ring_next(ebm_radio_t *r); /* done with these, get the next ones */
#endif

#endif
