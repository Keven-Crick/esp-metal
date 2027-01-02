/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. One receive-only interface for the radios of ESP32-C5, ESP32-S3 and ESP32-C6, without SDK, heap, ROM calls or libgcc.
 *
 *     static ebm_radio_t r;            // all zero is a valid setting
 *     ebm_radio_tune_info_t at;
 *     if (ebm_radio_open(&r) == EBM_RADIO_OK && ebm_radio_tune(&r, 2437000000ull, &at) == EBM_RADIO_OK) ...
 *
 * After that there are two ways to receive:
 *   1. a stream without a gap, filtered down to 250 kS/s and more, for as long as the program keeps reading. On the ESP32-C5 for as long as fits into the memory
 *   2. a burst at the rate of the capture unit, into memory, for signals that are too wide or too short for a stream
 *
 * NOTHING HERE TRANSMITS, and there is no call that could. Every tune and every capture reads the switches of the transmitter back. If one of them is not
 * off, the radio loses its power and refuses everything until it is opened again. These are checks inside the chip, not a measurement of its spectrum: read
 * DISCLAIMER.md before you connect an antenna.
 *
 * TUNING IS NOT RECEIVING. Each band in ebm_radio_caps() has the tier of docs/RF_EVIDENCE.md that was reached there. 0 means that nobody has tried.
 *
 * One chip per image. ESP32-S3 and ESP32-C6: radio_math.c, radio_core.c, radio_capture.c, radio_stream.c, and s3_radio_backend.c or c6_radio_backend.c. ESP32-C5:
 * c5_radio_backend.c, and its driver in c5/, which comes along with APP=rf_rx. */
#ifndef EBM_RADIO_H
#define EBM_RADIO_H

#if defined(C5)
#include "ebm_c5.h" /* has the types as well */
#else
#include "ebm_types.h"
#endif

/* What the functions return: EBM_RADIO_OK, or why not. */
enum {
    EBM_RADIO_OK          = 1,
    EBM_RADIO_BUSY        = -1,  /* not open yet, already open, or a stream is running */
    EBM_RADIO_RANGE       = -2,  /* no way to receive this frequency, or an argument out of range. Nothing was changed */
    EBM_RADIO_UNSUPPORTED = -3,  /* not with this chip, or not on this board */
    EBM_RADIO_BUS         = -4,  /* the analog part did not answer */
    EBM_RADIO_NO_LOCK     = -5,  /* the PLL did not settle on this frequency */
    EBM_RADIO_INTERLOCK   = -6,  /* a switch of the transmitter was not off. The radio has no power now */
    EBM_RADIO_HOT         = -7,  /* the chip is too hot. The radio has no power now. Open it again below 60 degrees */
    EBM_RADIO_LOST        = -8,  /* samples went missing inside a burst */
    EBM_RADIO_MEMORY      = -9,  /* the program lies in memory that the capture unit needs, or a buffer is too small */
    EBM_RADIO_NO_DATA     = -10  /* the capture unit delivers nothing */
};

/* Bands, tunings and samples share these flags. */
enum {
    EBM_RADIO_FUNDAMENTAL = 1u << 0, /* the main product of the mixer */
    EBM_RADIO_HARMONIC    = 1u << 1, /* another product: 13 to 40 dB less sensitive, and the main product comes in at the same time */
    EBM_RADIO_INVERTED    = 1u << 2, /* this product mirrors the spectrum */
    EBM_RADIO_LO_DIV_5_6  = 1u << 3, /* the divider behind the PLL is on */
    EBM_RADIO_ON_REQUEST  = 1u << 4, /* never chosen automatically: nobody has received anything there. Ask for the product */
    EBM_RADIO_EDGE        = 1u << 5, /* at the end of the PLL's range, where its lock can't be read. Only a received line shows it */
    EBM_RADIO_CONJUGATE   = 1u << 6, /* negate Q of these samples to get the spectrum the right way round */
    EBM_RADIO_TX_OFF      = 1u << 7  /* all switches of the transmitter were read back as off, before and after */
};

/* ---- What the chip can do ---- */

typedef struct {
    u64 lo_hz, hi_hz;    /* from here to here */
    i8 product;          /* n: receives at |n|/6 of the PLL, mirrored if n is negative. 0 on the ESP32-C5, where it says nothing */
    u8 flags;
    u8 tier;             /* the highest that the driver of this repository has reached anywhere in this band, 0 to 5 */
    u8 tier_elsewhere;   /* the highest that other projects have reported for this chip and band. Not our result */
} ebm_radio_band_t;

typedef struct {
    u32 rate_hz;
    u32 bits;            /* for each of I and Q */
} ebm_radio_format_t;

enum { EBM_RADIO_CONTINUOUS = 1u << 0, EBM_RADIO_BURST = 1u << 1, EBM_RADIO_ANT_SWITCH = 1u << 2, EBM_RADIO_HARMONICS = 1u << 3 };

typedef struct {
    const char *chip;
    u32 rx_only;         /* 1 */
    u32 modes;           /* EBM_RADIO_CONTINUOUS: a stream goes on between two calls of ebm_radio_stream_read(). EBM_RADIO_ANT_SWITCH: some boards with this chip have
                          * one, see ebm_radio_t.board */
    u32 tick_hz;         /* the unit of ebm_radio_block_t.first */
    u32 gain_max;        /* gain index, in steps of about 1 dB */
    const ebm_radio_band_t *band;
    u32 bands;
    const ebm_radio_format_t *stream, *burst;
    u32 streams, bursts;
} ebm_radio_caps_t;

int ebm_radio_caps(ebm_radio_caps_t *out);

/* ---- Open, tune, close ---- */

enum { EBM_RADIO_BOARD_UNKNOWN, EBM_RADIO_BOARD_XIAO_C6 }; /* unknown: no pin is touched */

typedef struct {
    /* Yours. Set these before ebm_radio_open(). 0 is right for most programs. */
    u32 board;           /* EBM_RADIO_BOARD_... */
    u32 antenna;         /* see ebm_radio_set_antenna() */
    i32 temp_limit_c;    /* 0: 65 */
    u32 gain;            /* gain index. 0: a good start, 57 */

    /* Yours as well, and ebm_radio_tune() looks at them every time. */
    i32 product;         /* 0: the best one for this frequency */
    i32 lo_offset_hz;    /* how far above the frequency the oscillator sits. 0: 4 MHz, and on the ESP32-C5 none. Streams of S3 and C6 need 4 MHz, upwards or
                          * downwards. Bursts with 8 and 5.333 MS/s need about 0, so take 1 (Hz) for them, and also for signals wider than 5 MHz at 16 MS/s. Then the
                          * receiver's own DC is in the middle of the signal */
    i32 louder;          /* streams of S3 and C6: how many times 6 dB more, after the filters, from -2 to 6. With 0, one step of 8 bits is one step of the converter, and one
                          * step of 4 bits is 4. That suits weak signals at the default gain. With 8 bits and -1, the strongest ones just fit */

    /* Called over and over while the driver waits for samples, and during a stream of S3 and C6 also every 3 to 6 us while it computes. That is for a USB port: if it does
     * not have the next packet within about 10 us, the PC can stay away for half a millisecond. On the ESP32-C5 it is called every 2 to 4 us and may take at most
     * service_cycles CPU cycles. If it takes much longer, the block ends there. */
    void (*service)(void *context);
    void *context;
    u32 service_cycles;  /* set by ebm_radio_stream_start() */
    i32 spare_cycles;    /* ESP32-C5: how many more there were at the tightest moment of the last block. Negative: a sample was taken late */

    /* The driver's. */
    u32 state, tx_checks, tx_failures, tx_failed;
    u32 temp_raw;
    u32 pll_word;
    i32 if_hz;
    u32 flags;
    u64 opened;
    u32 dc[4];
    i32 dc_left[2];
    u32 priv[16];
} ebm_radio_t;

typedef struct {
    u64 rf_hz;           /* what you asked for */
    u64 lo_hz;           /* where the oscillator really is for this product, to 1 Hz */
    u64 pll_hz;          /* and the PLL itself */
    u64 main_hz;         /* what the main product receives at the same time, far more sensitively. 0 if this is the main product */
    i32 if_hz;           /* where rf_hz lies in raw samples */
    u32 word;            /* tuning word of the PLL */
    i32 product;
    u32 flags;
    i32 locked;          /* 1, or 0. Always 0 with EBM_RADIO_EDGE */
    u32 code, code_low, code_high, code_expected; /* capacitor of the oscillator: in use, the ends of the range that holds the lock, and by the curve */
    u32 tier, tier_elsewhere;
    u32 tx_checks, tx_failures; /* since ebm_radio_open() */
    i32 temp_c_x100;
    i32 dc_i_x16, dc_q_x16; /* constant part that is left in raw samples, in 1/16 of a step. Near 8000 the converter is at the end of its range and hears nothing */
} ebm_radio_tune_info_t;

/* Power and one-time calibrations. Afterwards the receiver is still off. Without power after any error. */
int ebm_radio_open(ebm_radio_t *r);

/* Receive freq_hz. It picks the product and the PLL frequency, checks the transmitter before and after, and switches the receiver on. info can be 0.
 * EBM_RADIO_NO_LOCK leaves the receiver on where the PLL should be, so that a test can look at it. */
int ebm_radio_tune(ebm_radio_t *r, u64 freq_hz, ebm_radio_tune_info_t *info);

/* On S3 and C6 this takes 5 ms, or up to 20 next to a strong transmitter: with every gain, another constant part has to be taken out of the samples. */
int ebm_radio_set_gain(ebm_radio_t *r, u32 index);

/* Only with EBM_RADIO_BOARD_XIAO_C6: 0 is the antenna on the board, 1 the U.FL socket, and 2 disconnects both. What is as strong with 2 as with 1 does
 * not come in through the socket. Only between captures: an antenna that is switched on and off modulates what it reflects. */
int ebm_radio_set_antenna(ebm_radio_t *r, u32 ant);

/* 1 if every switch of the transmitter reads back as off right now, and has in every check since ebm_radio_open(). */
int ebm_radio_tx_interlock_ok(const ebm_radio_t *r);

/* Takes the power away. At any time: after an error, or as the first call of a program, because a USB reset keeps what the firmware before had switched on.
 * Returns EBM_RADIO_INTERLOCK if a check has failed since ebm_radio_open(). */
int ebm_radio_close(ebm_radio_t *r);

/* ---- Samples ----
 * 8 bits: a byte each for I and Q, and their value is the byte less 127.5, as in rtl_tcp. 4 bits: I in the low half of a byte, Q in the high half, both signed. In a
 * burst the rest is cut off and not rounded, so there add 0.5 to each.
 * 1 bit: 1 is negative. Four samples in a byte, the first one lowest, I below Q. 10 bits: a word for each sample as the converter gives it, I in bits 9:0 and
 * Q in bits 19:10, both signed. Nothing else is in that word if you mask the rest. */

typedef struct {
    u64 first;           /* when the first sample was taken, in ticks (ebm_radio_caps_t.tick_hz) since ebm_radio_open() */
    u64 lost;            /* how many samples are missing right before it */
    u32 samples;
    u32 rate_hz, bits;
    i32 if_hz;           /* where the tuned frequency lies in them. In a stream at most 300 Hz from 0, because the PLL has steps */
    u32 flags;           /* with EBM_RADIO_CONJUGATE they are still mirrored. Never in a stream */
    u32 clipped;         /* samples that hit the end of the range. In a stream of S3 and C6 also if signals beside the tuned frequency take up more than half the range of the
                          * converter, which its filters can't handle. Then take less gain */
} ebm_radio_block_t;

/* Mode 1. The rate has to be in ebm_radio_caps_t.stream. */
int ebm_radio_stream_start(ebm_radio_t *r, u32 rate_hz, u32 bits);

/* Takes at most this many bytes, a multiple of 32, and waits at most timeout_us for them. Returns how many it wrote, 0 if none came in time, or why the stream has
 * ended. S3 and C6 go on receiving between two calls, for up to 200 us. The ESP32-C5 does not: each call is a block of its own there, so take a long one. Whatever goes
 * missing is counted exactly, in lost. A block never has a hole inside, so the one in front of a hole can be shorter. */
int ebm_radio_stream_read(ebm_radio_t *r, void *to, u32 bytes, u32 timeout_us, ebm_radio_block_t *info);
int ebm_radio_stream_stop(ebm_radio_t *r);

/* Mode 2. The memory can be in several pieces, each a multiple of 4 bytes at an address that is one as well, filled in this order. They can be anywhere, in external
 * memory too, if that is fast enough. Only whole bursts count: if a sample is missing inside, this returns EBM_RADIO_LOST. At 80, 40 and 26.67 MS/s a burst has at most
 * 16,384 samples. */
typedef struct { void *at; u32 bytes; } ebm_radio_piece_t;
typedef struct {
    u32 rate_hz, bits;   /* in ebm_radio_caps_t.burst */
    u32 samples;         /* 0: as many as fit */
    u64 when;            /* first sample at this tick, as in ebm_radio_block_t.first. At least 350 us from now. 0: at once */
    const ebm_radio_piece_t *to;
    u32 pieces;
} ebm_radio_burst_t;
int ebm_radio_burst(ebm_radio_t *r, const ebm_radio_burst_t *what, ebm_radio_block_t *info);

/* Ticks between two events that repeat every period_us, with 16 bits behind the point: for bursts that follow a signal with a schedule. crystal_ppb: how much
 * too fast the board's crystal is. doppler_ppb: how much higher the signal arrives than it was sent. */
u64 ebm_radio_period_q16(u32 period_us, i32 crystal_ppb, i32 doppler_ppb);

#endif
