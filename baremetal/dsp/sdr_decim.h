/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Baseband decimator for software radio: complex samples at, say, 8 or 16 MS/s in, 100 to 500 kS/s out.
 *
 * Three stages:
 *   1. a third-order CIC filter lowers the rate by R
 *   2. a 10-tap filter lowers it by 2 and evens out the droop of stage 1
 *   3. a 39-tap half-band filter lowers it by 2 again, with the digital gain
 * Of the output rate, the middle 0.8 is usable: from -0.4 to +0.4 it is flat within 0.1 dB. Signals from outside that
 * fold into it are at least 55 dB down at its edges, 58 dB from -0.35 to +0.35, and 65 dB from -0.2 to +0.2. All frequencies
 * are delayed by the same 10 output samples. tests/test_multiband_sdr.c measures these figures.
 *
 * ebm_c99_sdr_decim is plain C for every chip. It adds up I and Q in one 32-bit word, so stage 1 needs three additions per
 * sample instead of six. ebm_pie_sdr_decim gives exactly the same output with the vector instructions of the ESP32-S3
 * (sdr_decim_s3.S). On other chips it is the C version. */
#ifndef EBM_SDR_DECIM_H
#define EBM_SDR_DECIM_H

#include "ebm_types.h"

/* Input: one byte per complex sample, I in the low and Q in the high 4 bits, both signed (EBM1 codec 2), or two signed
 * bytes, I first. Full scale is 8 or 128. The output is i16 I, Q, I, Q ... with full scale 32768. */
#define EBM_SDR_PACK4 0u
#define EBM_SDR_CS8   1u

#define EBM_SDR_BURST 40u /* complex output samples of the largest block */

typedef struct {
    u32 fmt, r, first, second; /* stage 1 lowers the rate by r. In C it does so in two parts, by first and by second */
    u32 rate;                  /* row of the rate table in sdr_decim.c */
    u32 block;                 /* outputs of stage 1 that stages 2 and 3 take at once */
    i32 shift;                 /* of stage 1, for 8-bit full scale */
    u32 half_shift;            /* of stage 3: 15 minus the gain in bits */
    u32 fill;                  /* of the open block: outputs of the first part in C, input samples with vector instructions */
    u32 done;                  /* outputs of stage 1 in the open block that are through stages 2 and 3, with vector instructions */
    u32 i[3], c[3], left;      /* first part with I and Q in one word: sums, previous outputs, samples to the next output */
    i16 t[2 * (16 + 160)] __attribute__((aligned(16))); /* between the parts. Old samples come first here and below */
    i16 a[2 * (8 + 160)] __attribute__((aligned(16)));  /* stage 1 to 2 */
    i16 b[2 * (40 + 80)] __attribute__((aligned(16)));  /* stage 2 to 3 */
#if defined(S3)
    i16 x[2][80 + 640] __attribute__((aligned(16)));    /* the input, I and Q */
    i16 taps1[24 * 8] __attribute__((aligned(16)));     /* coefficients for each way a window can start within a vector */
    i16 taps2[4 * 2 * 8] __attribute__((aligned(16)));
    i16 taps3[4 * 6 * 8] __attribute__((aligned(16)));
    u32 half_step[3][2] __attribute__((aligned(8)));    /* what each stage adds before its shift, as 64 bits */
#endif
} ebm_sdr_decim_t;

/* fs_in has to be fs_out * 4 * R with R one of 4, 5, 8, 10, 16, 20 and 40. From 16 MS/s that gives 1000, 800, 500, 400,
 * 250, 200 and 100 kS/s, from 8 MS/s half as much. gain is 0 to 6 steps of 6 dB; louder outputs are clipped at full
 * scale. Returns 0 if the rates or the gain don't fit. */
int ebm_sdr_decim_init(ebm_sdr_decim_t *d, u32 fs_in, u32 fs_out, u32 fmt, u32 gain);

/* Decimate n complex samples and return how many complex samples were written to out. They come in bursts, so out needs
 * room for n * fs_out / fs_in + EBM_SDR_BURST. The split into calls never changes the output.
 * ebm_pie_sdr_decim needs ebm_pie_dsp_enable (pie_kernels.h) once per CPU. It is fast when in is 16-byte aligned and n a
 * multiple of 16. It never reads outside in. Use one of the two functions per state, not both.
 *
 * The C version filters a whole block at a time, so now and then a call takes much longer than the others. The vector version
 * filters what its input completes, in groups of 4 outputs. So with the input for 4 outputs per call, something urgent such as
 * a USB port never waits for long, and with more per call it needs fewer cycles. */
u32 ebm_c99_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out);
u32 ebm_pie_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out);

/* n complex samples as rtl_tcp sends them: unsigned bytes I, Q, I, Q ..., with zero in the middle between 127 and 128. */
void ebm_sdr_u8(const i16 *iq, u8 *out, u32 n);

/* An EBM1 frame of n complex samples. The payload starts at frame + 28 and can be written in pieces, in between other work:
 *     u32 crc = ebm_sdr_open(frame, seq, n, 1);
 *     ebm_sdr_u8(iq, frame + 28, n);
 *     crc = ebm_crc32c(crc, frame + 28, 2u * n);
 *     ebm_sdr_seal(frame, crc);
 * With u8_iq it is 2n bytes from ebm_sdr_u8. In EBM1 terms these are n raw 16-bit values, so host/ebm_stream.py can check
 * them, and host/sdr_bridge.py passes the bytes on as they are. Otherwise it is 4n bytes of i16 I and Q. Call
 * ebm_crc32c_init once before. */
u32 ebm_sdr_open(u8 *frame, u32 seq, u32 n, int u8_iq);
void ebm_sdr_seal(u8 *frame, u32 crc);

/* The 53 bytes that end a recording. seq is the number after the last frame, lost of them were never sent, and samples is what
 * all of them would hold in EBM1's count: n per frame with u8_iq, otherwise 2n. */
void ebm_sdr_close(u8 *frame, u32 seq, u32 lost, u64 samples, int ok);

#endif
