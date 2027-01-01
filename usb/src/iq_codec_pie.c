// SPDX-License-Identifier: MIT OR Apache-2.0
#include "ebm_codec.h"

#if defined(S3) && defined(EBM_BAREMETAL) && !defined(EBM_HOST)
extern void ebm_pie_delta_zigzag_s3(const int16_t *x, uint32_t b, uint32_t m,
                                    uint32_t lanes, uint32_t *u);
#endif

// Widened 128-bit delta + zigzag predictor:
//   - On ESP32-S3 bare-metal: calls hand-written Xtensa PIE 128-bit SIMD
//     assembly (baremetal/dsp/codec_pie_s3.S, 8 x int16 per loop with exact
//     32-bit widening via ee.vld.128.ip, ee.src.q, ee.vzip.16, ee.vsubs.s32).
//   - On ESP32-C3, classic ESP32 LX6, and host builds: portable zero-heap C99
//     widened arithmetic matching the PIE kernel bit-for-bit.
void ebm_delta_zigzag_pie(const int16_t *x, size_t b, size_t m, unsigned l,
                          uint32_t *u) {
#if defined(S3) && defined(EBM_BAREMETAL) && !defined(EBM_HOST)
  if (((uintptr_t)x & 15u) == 0u && ((uintptr_t)u & 15u) == 0u &&
      (b & 7u) == 0u && (l == 1u || l == 2u)) {
    ebm_pie_delta_zigzag_s3(x, (uint32_t)b, (uint32_t)m, (uint32_t)l, u);
    return;
  }
#endif
  size_t j = 0;
  if (!b) {
    for (; j < m && j < 8; j++) {
      int32_t d = (int32_t)x[j] - (j < l ? 0 : (int32_t)x[j - l]);
      u[j] = (uint32_t)(d < 0 ? -2 * d - 1 : 2 * d);
    }
  }
  for (; j + 8 <= m; j += 8) {
    const int16_t *a = x + b + j;
    const int16_t *prev = a - l;
    for (unsigned t = 0; t < 8; t++) {
      int32_t d = (int32_t)a[t] - (int32_t)prev[t];
      u[j + t] = (uint32_t)(2 * d) ^ (0u - (unsigned)(d < 0));
    }
  }
  for (; j < m; j++) {
    size_t i = b + j;
    int32_t d = (int32_t)x[i] - (i < l ? 0 : (int32_t)x[i - l]);
    u[j] = (uint32_t)(d < 0 ? -2 * d - 1 : 2 * d);
  }
}

size_t ebm_encode_pie(unsigned c, unsigned l, const int16_t *x, size_t n,
                      uint8_t *p, size_t cap, uint8_t *o) {
  if (c != EBM_DELTA_RICE || !x || !p || !o || ((uintptr_t)x & 15) || !n ||
      n > EBM_MAX_SAMPLES || (l != 1 && l != 2) || n % l)
    return ebm_encode(c, l, x, n, p, cap, o);
  *o = 0;
  return ebm_rice(x, n, l, p, cap, ebm_delta_zigzag_pie);
}
