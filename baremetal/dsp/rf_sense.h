/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Motion and breathing from the way a room changes a radio signal. Fixed point: no float, no heap, no ROM calls,
 * no libgcc. One sensor takes less than 4 KB, plus 6.6 KB of tables that dsp/fft_q15.c shares between all of them.
 *
 * Nothing in here receives anything. An image without an SDK has no Wi-Fi, so it has no channel estimates (CSI) either. It can
 * only use what the chip measures without vendor code: an envelope detector or a radar module on the ADC, the RSSI of an
 * SX1262, or the size of blocks of I/Q samples. examples/csi_streamer gets real CSI through ESP-IDF and runs this same file.
 *
 * What the states mean, and what they do not:
 *   QUIET          Nothing moves enough to see it. That does not prove an empty room: somebody who sits still, and whose
 *                  breathing does not reach the signal, looks the same.
 *   PRESENT_STILL  No motion for 38 s, but one clear line between 9 and 27 per minute. Most likely somebody breathes.
 *                  A slow fan or a swinging cable makes the same line. The rate is the average over 25.6 s, so it follows
 *                  slowly, and it stays for up to 15 s after the breathing stops.
 *   MOVING         The part between 0.5 and 5 Hz is far above the noise. What moves, where, and how many: unknown.
 *   IMPACT_SPIKE   A sudden burst, then calm. A slammed door does it too, and with fewer than 50 frames per second weak ones
 *                  are missed. This is not a fall detector.
 * Not for medical or safety use. Whether it senses anything in a real room has not been tried yet.
 *
 * Tested so far:
 *   Computed signals   ESP32-S3, C3, C5 and the classic ESP32 give exactly the results of a PC, from RAM (L3) and in two starts
 *                      from flash (L4). The two images for the ESP32-C6 are only built (L2).
 *   Live from the ADC  On the S3, the C3 and the classic ESP32, two reports per second without a gap, but with nothing connected.
 *                      On the classic ESP32 the pin, GPIO34, always read 0. A wrong input would read 0 as well, so it is not
 *                      shown yet that this pin is really measured.
 *
 * Start it while nothing moves: the first 3 s teach it the noise. If something did move, it finds the noise by itself within
 * about 15 s of calm. If the noise itself grows, that looks like motion until the limit has followed. It doubles in 9 minutes.
 *
 * A radar module for 10 or 24 GHz shows motion well, but rarely a rate: a breath moves the chest by more than a quarter of the
 * wavelength, and then the output goes up and down several times per breath. At 2.4 and 5 GHz it does not. */
#ifndef EBM_RF_SENSE_H
#define EBM_RF_SENSE_H

#include "ebm_types.h"

#define RF_SENSE_MAX_SUB   64u
#define RF_SENSE_TICK_HZ   10u   /* the rate of all work inside */
#define RF_SENSE_WINDOW    256u  /* ticks in one spectrum: 25.6 s */
#define RF_SENSE_TRACE     5u    /* ticks per report: two reports per second */
#define RF_SENSE_AVERAGE   16u   /* ticks in the motion measure: 1.6 s */
#define RF_SENSE_CELLS     16u
#define RF_SENSE_STEP      8     /* I/Q and scalar input: one step of your sensor */
#define RF_SENSE_LINE_MAX  640u  /* bytes for rf_sense_line() */

/* What goes in. */
enum {
    RF_SENSE_CSI,     /* 1 to 64 complex subcarriers. Only their size counts: from packet to packet the phase is random. From 8
                       * on, each frame is divided by its own mean, so gain changes in the receiver do not count as motion.
                       * Spread them over the whole channel: neighbours fade together, and then that removes the motion too. */
    RF_SENSE_IQ,      /* one complex sample of a receiver that keeps its phase, such as a radar with I and Q outputs */
    RF_SENSE_SCALAR   /* one number: power, RSSI, an envelope detector or a radar output on an ADC */
};

/* What comes out. */
enum { RF_SENSE_QUIET, RF_SENSE_PRESENT_STILL, RF_SENSE_MOVING, RF_SENSE_IMPACT_SPIKE };

/* Powers are in parts per million of the mean amplitude squared for CSI, and in hundredths of a squared sensor step for the
 * other two. */
typedef struct {
    u32 seq;                    /* 0, 1, 2, ... */
    u32 t_ms;                   /* since the start, by the clock of the input */
    u32 state;
    u32 calm_pct;               /* a breathing rate needs 38 s without motion: this much of it has passed */
    u32 breath_valid;           /* 1 only if the line passes every check */
    u32 breath_bpm_x10;         /* breaths per minute, times 10. 0 unless breath_valid is 1 */
    i32 breath_snr_db_x10;      /* strongest line between 9 and 27 per minute over the noise around it. 12 dB is the limit */
    u32 impacts;                /* bursts since the start */
    i32 level_x10;              /* what stands still, in input steps times 10 */
    u32 variance;               /* all movement in the last 1.6 s */
    u32 motion;                 /* its part from 0.5 to 5 Hz */
    u32 threshold;              /* motion above this counts */
    u32 breath;                 /* 0.15 to 0.45 Hz, over the last 25.6 s */
    u32 spectral;               /* 0.04 to 5 Hz, over the last 25.6 s */
    i16 trace[RF_SENSE_TRACE];  /* the movement that all channels share, one value per tick, to draw it */
    u8  sub[RF_SENSE_CELLS];    /* movement per group of neighbouring subcarriers, in dB */
    u8  band[RF_SENSE_CELLS];   /* spectrum from 0.04 to 5 Hz, in dB. rf_sense_band_edge[] has the limits */
} rf_sense_report_t;

typedef struct {
    rf_sense_report_t report;   /* the latest. All that follows is private */
    u32 kind, channels, pie;
    u32 period_us, phase_us, frames, ticks, skipped, reports, fresh;
    u32 calm, hold, impact_hold, line_for, last_bpm;
    u32 burst_age, burst_peak, burst_before, burst_after, activity;
    u32 level, total_sum, motion_sum, threshold;
    u64 floor;
    u32 total_ring[RF_SENSE_AVERAGE], motion_ring[RF_SENSE_AVERAGE];
    u32 cell[RF_SENSE_CELLS];
    i32 sum[RF_SENSE_MAX_SUB], mean[RF_SENSE_MAX_SUB], common[RF_SENSE_MAX_SUB];
    i32 filter[RF_SENSE_MAX_SUB][2];
    i16 before[RF_SENSE_MAX_SUB];
    i16 history[RF_SENSE_WINDOW];
    i16 weight[RF_SENSE_MAX_SUB] __attribute__((aligned(16)));
    /* Work space for one frame, one tick or one spectrum at a time. */
    union {
        struct { i16 iq[2u * RF_SENSE_MAX_SUB]; u32 power[RF_SENSE_MAX_SUB]; } frame;
        struct { i16 moved[RF_SENSE_MAX_SUB], fast[RF_SENSE_MAX_SUB], jump[RF_SENSE_MAX_SUB]; } tick;
        i16 window[RF_SENSE_WINDOW];
    } a __attribute__((aligned(16)));
    union {
        i16 bins[2u * RF_SENSE_WINDOW];
        struct { i16 used[RF_SENSE_WINDOW]; u32 power[RF_SENSE_WINDOW / 2u]; } half;
    } b __attribute__((aligned(16)));
} rf_sense_t;

/* First bins of the 16 cells of band[], and the end of the last one. A bin is 10/256 Hz wide. */
extern const u8 rf_sense_band_edge[RF_SENSE_CELLS + 1u];

/* kind: RF_SENSE_CSI, RF_SENSE_IQ or RF_SENSE_SCALAR. n_sub: subcarriers per CSI frame, 1 to 64. rate_hz: frames per second, 10 to
 * 1000. Returns 0 if one of them is out of range. On the ESP32-S3 call it on the core that will use it. */
int rf_sense_init(rf_sense_t *s, u32 kind, u32 n_sub, u32 rate_hz);

/* Each takes one frame and returns 1 if it completed a report. dt_us: time since the frame before, for sources without a fixed
 * rate such as Wi-Fi packets. 0 stands for one period of rate_hz. After 2 s without a frame the breathing window starts over.
 * CSI pairs can be (I, Q) or (Q, I). I/Q and scalar values: 8 for each step of your sensor, within +-32767. For example the sum
 * of eight 12-bit ADC readings, or an RSSI in dBm times 8. */
int rf_sense_push_csi_i8(rf_sense_t *s, const i8 *iq, u32 dt_us);
int rf_sense_push_csi_i16(rf_sense_t *s, const i16 *iq, u32 dt_us);
int rf_sense_push_iq(rf_sense_t *s, i32 i, i32 q, u32 dt_us);
int rf_sense_push_scalar(rf_sense_t *s, i32 value, u32 dt_us);

/* For receivers that deliver blocks of fast I/Q samples: the effective size of a block of 1 to 65535 pairs, times 8. Push it as a
 * scalar. Samples beyond +-2047 can make it too large for that. */
u32 rf_sense_envelope(const i16 *iq, u32 n_pairs);

const char *rf_sense_state_name(u32 state);

/* The latest report as one line, SENSE1 {json}, for web/sense.html. source: up to 15 letters, digits, '-' or '_' that say where
 * the input comes from. out needs RF_SENSE_LINE_MAX bytes. Returns the length without the final 0. */
u32 rf_sense_line(const rf_sense_t *s, const char *source, char *out);

/* A computed room for tests: four fixed paths, one by way of a person, receiver noise and gain steps. Scenes have the names of
 * the states that they should lead to, and can change from frame to frame. */
typedef struct {
    u32 seed, rate_hz, bpm_x10;
    u32 frame, scene, scene_frame;
    u32 path_turn, limb_turn, breath_turn; /* 2^32 is one turn */
    i32 size;                              /* of the path by way of the person */
} rf_sense_room_t;
void rf_sense_room_init(rf_sense_room_t *r, u32 seed, u32 rate_hz, u32 bpm_x10);
void rf_sense_room_frame(rf_sense_room_t *r, u32 scene, i8 *iq, u32 n_sub);

/* The same check for a PC and for every chip. It runs the four scenes and a control whose input only flips its lowest bit.
 * pie: 0 keeps an ESP32-S3 off its vector unit. now: a cycle counter, or 0. emit: gets the last line of each scene, or 0.
 * All arithmetic is exact, so the hash over all lines is the same everywhere. Returns 1 if everything is right. */
#define RF_SENSE_CHECK_SCENES 5u
#define RF_SENSE_CHECK_HASH   0x68fd6477u
typedef struct {
    u32 passed;          /* one bit per scene, 31 if all are right */
    u32 false_breaths;   /* breathing rates where nobody breathes: has to be 0 */
    u32 hash;            /* has to be RF_SENSE_CHECK_HASH */
    u32 frame_cycles;    /* average for a frame of 64 subcarriers */
    u32 report_cycles;   /* the longest one: it completed a tick and a report */
} rf_sense_check_t;
int rf_sense_check(rf_sense_t *s, u32 pie, u32 (*now)(void), void (*emit)(const char *line), rf_sense_check_t *result);

#endif
