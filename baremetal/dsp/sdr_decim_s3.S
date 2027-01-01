/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Vector instructions of the ESP32-S3 for sdr_decim.c, CALL0 ABI. Only a2-a9, q0-q7, ACCX, SAR and the loop registers change.
 * tests/test_multiband_sdr.c can execute the listing of a built image on a PC and checks every load and store. */
#if defined(S3)
    .text

    .macro  function name
    .balign 4
    .global \name
    .type   \name,@function
\name:
    .endm

/* void ebm_sdr_split_pack4(const u8 *in, i16 *i, i16 *q, u32 groups)
 * 16 samples per group: the low 4 bits of every byte times 4096 to i, the high 4 bits to q. */
    function ebm_sdr_split_pack4
    addi    a1, a1, -16
    movi    a8, 0x10
    movi    a9, 0xf0
    s8i     a8, a1, 0
    s8i     a9, a1, 1
    mov     a8, a1
    ee.vldbc.8.ip   q7, a8, 1
    ee.vldbc.8.ip   q6, a8, 0
    addi    a1, a1, 16
    ssai    0                       /* products keep their low 8 bits */
    loopnez a5, 1f
    ee.vld.128.ip   q0, a2, 16
    ee.zero.q       q2
    ee.vmul.s8      q1, q0, q7      /* I << 4 */
    ee.andq         q0, q0, q6      /* Q << 4 */
    ee.zero.q       q3
    ee.vzip.8       q2, q1          /* a zero below each byte: << 8 */
    ee.vzip.8       q3, q0
    ee.vst.128.ip   q2, a3, 16
    ee.vst.128.ip   q1, a3, 16
    ee.vst.128.ip   q3, a4, 16
    ee.vst.128.ip   q0, a4, 16
1:  ret

/* void ebm_sdr_split_cs8(const u8 *in, i16 *i, i16 *q, u32 groups)
 * 16 samples per group: the bytes I, Q, I, Q ... times 256. */
    function ebm_sdr_split_cs8
    loopnez a5, 1f
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a2, 16
    ee.zero.q       q2
    ee.vunzip.8     q0, q1          /* all I, all Q */
    ee.zero.q       q3
    ee.vzip.8       q2, q0
    ee.vzip.8       q3, q1
    ee.vst.128.ip   q2, a3, 16
    ee.vst.128.ip   q0, a3, 16
    ee.vst.128.ip   q3, a4, 16
    ee.vst.128.ip   q1, a4, 16
1:  ret

/* void ebm_sdr_copy(i16 *to, const i16 *from, u32 vectors)
 * The two may overlap if to is lower. */
    function ebm_sdr_copy
    loopnez a4, 1f
    ee.vld.128.ip   q0, a3, 16
    ee.vst.128.ip   q0, a2, 16
1:  ret

/* void NAME(const i16 *x, const i16 *taps, i16 *y, u32 n, u32 shift, const u32 *half_step)
 *      a2 = x, a3 = taps, a4 = y, a5 = n, a6 = shift, a7 = half_step
 *
 * y[m] = (half_step + sum of x * taps) >> shift. Window m starts at sample first + m * decim of x. It covers a fixed number
 * of whole vectors from the one with that sample on. The taps are already shifted to match: one set of vectors for each way
 * a window can start within a vector, in turn (place() in sdr_decim.c).
 *
 * The windows of one pass through the loop are a single stream of vectors. Each multiplication loads the next vector of x,
 * and the instruction after it loads the taps one further on. By the pipeline table in the manual nothing ever waits then:
 * 2 cycles per vector and 3 per window, or 4 with clipping. At the end of the stream one more vector of x has been loaded. It
 * holds the first of the samples that the next block looks back to. */

    .macro  x_step k                /* .Lstep = bytes from vector k of x to vector k + 1 */
    .set    .Lstep, 16 * ((.Lfirst + ((\k) + 1) / .Lvectors * .Ldecim) / 8 + ((\k) + 1) % .Lvectors)
    .set    .Lstep, .Lstep - 16 * ((.Lfirst + (\k) / .Lvectors * .Ldecim) / 8 + (\k) % .Lvectors)
    .endm

    .macro  load_taps q, k          /* vector k of the taps */
    ee.vld.128.ip   \q, a3, 16 * (((\k) + 1) % .Ltaps - (\k) % .Ltaps)
    .endm

    .macro  filter name, vectors, decim, first, sets, log2_windows, clip, y_step
    .set    .Lvectors, \vectors
    .set    .Ldecim, \decim
    .set    .Lfirst, \first
    .set    .Ltaps, \vectors * \sets
    function \name
    srli    a5, a5, \log2_windows
    x_step  0
    ee.vld.128.ip   q0, a2, .Lstep
    load_taps q2, 0
    load_taps q3, 1
    ee.ld.accx.ip   a7, 0
    loopnez a5, 1f
    .set    .Lk, 0
    .rept   \vectors << \log2_windows
    x_step  .Lk + 1
    .if     .Lk & 1
    ee.vmulas.s16.accx.ld.ip q0, a2, .Lstep, q1, q3
    load_taps q3, .Lk + 2
    .else
    ee.vmulas.s16.accx.ld.ip q1, a2, .Lstep, q0, q2
    load_taps q2, .Lk + 2
    .endif
    .if     .Lk % \vectors == \vectors - 1
    ee.srs.accx     a8, a6, 0
    ee.ld.accx.ip   a7, 0
    .if     \clip
    clamps  a8, a8, 15
    .endif
    s16i    a8, a4, .Lk / \vectors * \y_step
    .endif
    .set    .Lk, .Lk + 1
    .endr
    addi    a4, a4, \y_step << \log2_windows
1:  ret
    .endm

/* Stage 1. first, below 8, is where lead() in sdr_decim.c puts the oldest sample that window 0 needs. */
    filter  ebm_sdr_fir_r4,    2,  4, 2, 2, 1, 0, 2
    filter  ebm_sdr_fir_r5,    3,  5, 0, 8, 3, 0, 2
    filter  ebm_sdr_fir_r8,    3,  8, 2, 1, 1, 0, 2
    filter  ebm_sdr_fir_r10,   5, 10, 6, 4, 2, 0, 2
    filter  ebm_sdr_fir_r16,   6, 16, 2, 1, 0, 0, 2
    filter  ebm_sdr_fir_r20,   8, 20, 2, 2, 1, 0, 2
    filter  ebm_sdr_fir_r40,  15, 40, 2, 1, 1, 0, 2
/* Stages 2 and 3. */
    filter  ebm_sdr_fir_droop, 2,  2, 0, 4, 2, 1, 2
    filter  ebm_sdr_fir_half,  6,  2, 0, 4, 2, 1, 4
#endif
