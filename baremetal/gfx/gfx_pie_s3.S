/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 PIE 128-bit SIMD RGB565 rasterizer kernels (Xtensa CALL0 ABI).
 * All pointers entering these kernels are 16-byte aligned; n8 = count of 8-pixel vectors. */
#if defined(S3)
    .text
    .align 4

/* void ebm_pie_fill_span(u16 *dst, u32 n8, const u16 *color_ptr)
 * a2 = dst (16-byte aligned), a3 = n8, a4 = color_ptr (2-byte aligned) */
    .balign 4
    .global ebm_pie_fill_span
    .type ebm_pie_fill_span,@function
ebm_pie_fill_span:
    beqz    a3, .Lfill_done
    ee.vldbc.16.ip q0, a4, 0
    loop    a3, .Lfill_done
    ee.vst.128.ip q0, a2, 16
.Lfill_done:
    ret
    .size ebm_pie_fill_span, .-ebm_pie_fill_span

/* void ebm_pie_blit_opaque_span(u16 *dst, const u16 *src, u32 n8)
 * a2 = dst, a3 = src, a4 = n8 */
    .balign 4
    .global ebm_pie_blit_opaque_span
    .type ebm_pie_blit_opaque_span,@function
ebm_pie_blit_opaque_span:
    beqz    a4, .Lblit_done
    loop    a4, .Lblit_done
    ee.vld.128.ip q0, a3, 16
    ee.vst.128.ip q0, a2, 16
.Lblit_done:
    ret
    .size ebm_pie_blit_opaque_span, .-ebm_pie_blit_opaque_span

/* void ebm_pie_blit_colorkey_span(u16 *dst, const u16 *src, u32 n8, const u16 *key_ptr)
 * Branchless 8-pixel RGB565 transparent colorkey blit:
 *   mask = (src == key) ? 0xFFFF : 0x0000
 *   out  = (dst & mask) | (src & ~mask) */
    .balign 4
    .global ebm_pie_blit_colorkey_span
    .type ebm_pie_blit_colorkey_span,@function
ebm_pie_blit_colorkey_span:
    beqz    a4, .Lck_done
    ee.vldbc.16.ip q4, a5, 0
    loop    a4, .Lck_done
    ee.vld.128.ip  q0, a2, 0        /* dst */
    ee.vld.128.ip  q1, a3, 16       /* src */
    ee.vcmp.eq.s16 q2, q1, q4       /* 0xFFFF where src == key */
    ee.notq        q3, q2           /* 0xFFFF where src != key */
    ee.andq        q0, q0, q2       /* keep dst where transparent */
    ee.andq        q1, q1, q3       /* keep src where opaque */
    ee.orq         q0, q0, q1
    ee.vst.128.ip  q0, a2, 16
.Lck_done:
    ret
    .size ebm_pie_blit_colorkey_span, .-ebm_pie_blit_colorkey_span

/* void ebm_pie_blend50_span(u16 *dst, const u16 *src, u32 n8, const u16 *consts4)
 * Bit-exact 50/50 RGB565 blend without signed-16 saturation across all 65536x65536 pairs:
 *   consts4 = { 0x7BEF, 0x0821, 0x4000, 0x8000 }
 *   x = (a >> 1) & 0x7BEF  (in [0, 31727]; clears sign-fill from arithmetic ee.vsr.32)
 *   y = (b >> 1) & 0x7BEF  (in [0, 31727])
 *   c = a & b & 0x0821     (in [0, 2081])
 *   s = ((x - 0x4000) + (y - 0x4000)) + c  (exact in [-32768, +32767], zero saturation)
 *   out = s ^ 0x8000       (exact (x + y + c) in [0, 65535]) */
    .balign 4
    .global ebm_pie_blend50_span
    .type ebm_pie_blend50_span,@function
ebm_pie_blend50_span:
    beqz    a4, .Lblend_done
    movi    a6, 1
    wsr.sar a6
    ee.vldbc.16.ip q4, a5, 2        /* 0x7BEF */
    ee.vldbc.16.ip q5, a5, 2        /* 0x0821 */
    ee.vldbc.16.ip q6, a5, 2        /* 0x4000 */
    ee.vldbc.16.ip q7, a5, 0        /* 0x8000 */
    loop    a4, .Lblend_done
    ee.vld.128.ip  q0, a2, 0        /* a = dst */
    ee.vld.128.ip  q1, a3, 16       /* b = src */
    ee.andq        q2, q0, q1       /* a & b */
    ee.andq        q2, q2, q5       /* c = a & b & 0x0821 */
    ee.vsr.32      q0, q0           /* a >> 1 */
    ee.vsr.32      q1, q1           /* b >> 1 */
    ee.andq        q0, q0, q4       /* x = (a & 0xF7DE) >> 1 */
    ee.andq        q1, q1, q4       /* y = (b & 0xF7DE) >> 1 */
    ee.vsubs.s16   q0, q0, q6       /* x - 0x4000 */
    ee.vsubs.s16   q1, q1, q6       /* y - 0x4000 */
    ee.vadds.s16   q0, q0, q1       /* (x - 0x4000) + (y - 0x4000) */
    ee.vadds.s16   q0, q0, q2       /* + c */
    ee.xorq        q0, q0, q7       /* + 0x8000 mod 65536 */
    ee.vst.128.ip  q0, a2, 16
.Lblend_done:
    ret
    .size ebm_pie_blend50_span, .-ebm_pie_blend50_span

/* void ebm_pie_bswap16_span(u16 *buf, u32 n16)
 * In-place 128-bit PIE byte-swap of 16 RGB565 pixels (32 bytes) per iteration:
 * a2 = buf (16-byte aligned), a3 = n16 */
    .balign 4
    .global ebm_pie_bswap16_span
    .type ebm_pie_bswap16_span,@function
ebm_pie_bswap16_span:
    beqz    a3, .Lbswap_done
    mov     a4, a2
    loop    a3, .Lbswap_done
    ee.vld.128.ip  q0, a2, 16
    ee.vld.128.ip  q1, a2, 16
    ee.vunzip.8    q0, q1
    ee.vzip.8      q1, q0
    ee.vst.128.ip  q1, a4, 16
    ee.vst.128.ip  q0, a4, 16
.Lbswap_done:
    ret
    .size ebm_pie_bswap16_span, .-ebm_pie_bswap16_span
#endif
