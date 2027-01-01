/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 PIE 128-bit SIMD lossless sample codec accelerator declarations. */
#ifndef EBM_CODEC_PIE_S3_H
#define EBM_CODEC_PIE_S3_H

#include "ebm_types.h"

/* Enable ESP32-S3 PIE coprocessor (CPENABLE |= 9). No-op on non-S3 / host builds. */
static inline void ebm_codec_pie_enable(void)
{
#if defined(S3) && !defined(EBM_HOST)
    u32 cp = 0u;
    __asm__ volatile ("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile ("wsr.cpenable %0; rsync" :: "a"(cp | 9u) : "memory");
#endif
}

#if defined(S3) && !defined(EBM_HOST)
void ebm_pie_delta_zigzag_s3(const i16 *x, u32 b, u32 m, u32 lanes, u32 *u);
#endif

#endif
