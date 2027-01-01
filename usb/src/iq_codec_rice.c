// SPDX-License-Identifier: MIT OR Apache-2.0
// EBM_DELTA_RICE for speed: the same bytes as ebm_encode, written a word at a
// time, so little-endian machines only. ESP32-S3 bare-metal builds hand whole
// groups of 32 samples to baremetal/dsp/rice_pie_s3.S.
#include "ebm_codec.h"

typedef uint32_t __attribute__((may_alias)) word; // over the byte buffer

// rice_pie_s3.S uses these offsets.
typedef struct {
  word *p, *end;     // next word, first word that is not wholly inside cap
  uint32_t acc, pos; // the word being filled and its used bits, 0..31
} writer;

#if defined(S3) && defined(EBM_BAREMETAL) && !defined(EBM_HOST)
extern int ebm_rice_groups_s3(const int16_t *x, uint32_t groups, uint32_t lanes,
                              writer *w);
#endif

static inline int put_zeros(writer *w, uint32_t n) {
  for (w->pos += n; w->pos > 31; w->pos -= 32) {
    if (w->p == w->end)
      return 0;
    *w->p++ = w->acc;
    w->acc = 0;
  }
  return 1;
}

static inline int put_bits(writer *w, uint32_t v, uint32_t width) {
  w->acc |= v << w->pos;
  w->pos += width;
  if (w->pos < 32)
    return 1;
  if (w->p == w->end)
    return 0;
  *w->p++ = w->acc;
  w->pos -= 32;
  w->acc = v >> (width - w->pos);
  return 1;
}

static inline uint32_t zigzag(int32_t d) {
  return (uint32_t)d << 1 ^ (uint32_t)(d >> 31);
}

static int group(writer *out, const int16_t *x, size_t b, uint32_t m,
                 unsigned l) {
  uint32_t u[32], sum = 0, j = 0, k = 0;
  x += b;
  for (; !b && j < l; j++)
    sum += u[j] = zigzag(x[j]);
  for (; j < m; j++)
    sum += u[j] = zigzag(x[j] - x[(int)j - (int)l]);
  for (uint32_t mean = m == 32 ? sum >> 5 : sum / m; mean > 1; mean >>= 1)
    k++;
  // Five bits of k, then per value the quotient in zeros, a one, k low bits.
  writer w = *out;
  uint32_t mask = (1u << k) - 1;
  if (!put_bits(&w, k, 5))
    return 0;
  for (j = 0; j < m; j++)
    if (!put_zeros(&w, u[j] >> k) ||
        !put_bits(&w, (u[j] & mask) << 1 | 1, k + 1))
      return 0;
  *out = w;
  return 1;
}

size_t ebm_rice_encode(unsigned l, const int16_t *x, size_t n, uint8_t *dst,
                       size_t cap) {
  if (!x || !dst || (uintptr_t)dst % 4 || !n || n > EBM_MAX_SAMPLES ||
      (l != 1 && l != 2) || n % l)
    return 0;
  size_t b = 0;
  writer w = {(word *)dst, (word *)dst + cap / 4, 0, 0};
#if defined(S3) && defined(EBM_BAREMETAL) && !defined(EBM_HOST)
  if ((uintptr_t)x % 16 == 0) {
    b = n - n % 32;
    if (!ebm_rice_groups_s3(x, b / 32, l, &w))
      return 0;
  }
#endif
  for (; b < n; b += 32)
    if (!group(&w, x, b, n - b < 32 ? n - b : 32, l))
      return 0;
  size_t bytes = (size_t)((uint8_t *)w.p - dst);
  for (; w.pos; w.pos -= w.pos < 8 ? w.pos : 8, w.acc >>= 8) {
    if (bytes == cap)
      return 0;
    dst[bytes++] = (uint8_t)w.acc;
  }
  return bytes;
}
