// SPDX-License-Identifier: MIT OR Apache-2.0
#ifndef EBM_CODEC_H
#define EBM_CODEC_H
#if defined(EBM_BAREMETAL) && !defined(EBM_HOST)
#include "ebm_types.h"
#ifndef INT16_MIN
#define INT16_MIN (-32768)
#endif
#ifndef INT16_MAX
#define INT16_MAX (32767)
#endif
#else
#include <stddef.h>
#include <stdint.h>
#endif
#ifdef __cplusplus
extern "C" {
#endif
enum {
  EBM_RAW,
  EBM_DELTA_RICE,
  EBM_PACK4_IQ,
  EBM_MAX_SAMPLES = 65536,
  EBM_MAX_BYTES = 262144
};
// Disjoint caller-owned buffers. n counts signed scalar components. lanes=1
// or 2. Encode returns bytes, decode returns components; zero means discard
// output. PACK4 saturates; overflow is set on any clipping. All other codecs
// are exact.
typedef size_t ebm_encoder(unsigned codec, unsigned lanes, const int16_t *x,
                           size_t n, uint8_t *dst, size_t cap,
                           uint8_t *overflow);
ebm_encoder ebm_encode, ebm_encode_pie;
void ebm_delta_zigzag_scalar(const int16_t *x, size_t b, size_t m,
                             unsigned lanes, uint32_t *u);
void ebm_delta_zigzag_pie(const int16_t *x, size_t b, size_t m,
                          unsigned lanes, uint32_t *u);
void ebm_delta_zigzag_naive16_wrap(const int16_t *x, size_t b, size_t m,
                                   unsigned lanes, uint32_t *u);
size_t ebm_rice(const int16_t *, size_t, unsigned, uint8_t *, size_t,
                void (*)(const int16_t *, size_t, size_t, unsigned,
                         uint32_t *));
// EBM_DELTA_RICE, bit for bit the output of ebm_encode but several times faster.
// dst is word aligned. Bare-metal ESP32-S3 builds need ebm_codec_pie_enable()
// first and are fastest if x is 16-byte aligned.
size_t ebm_rice_encode(unsigned lanes, const int16_t *x, size_t n, uint8_t *dst,
                       size_t cap);
size_t ebm_decode(unsigned codec, unsigned lanes, const uint8_t *src,
                  size_t bytes, int16_t *dst, size_t cap, size_t n);
#ifdef __cplusplus
}
#endif
#endif
