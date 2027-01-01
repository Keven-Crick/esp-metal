// SPDX-License-Identifier: MIT OR Apache-2.0
#include "ebm_codec.h"
static int valid(unsigned c, unsigned l, size_t n) {
  return n && n <= EBM_MAX_SAMPLES && (l == 1 || l == 2) && n % l == 0 &&
         (c < 2 || (c == 2 && l == 2));
}
static unsigned nib(int x, uint8_t *o) {
  if (x < -8 || x > 7) {
    *o = 1;
    return x < 0 ? 8 : 7;
  }
  return (unsigned)x & 15;
}
static int signed_bits(unsigned x, unsigned sign) {
  return (int)(x ^ sign) - (int)sign;
}
void ebm_delta_zigzag_scalar(const int16_t *x, size_t b, size_t m,
                             unsigned l, uint32_t *u) {
  for (size_t j = 0; j < m; j++) {
    size_t i = b + j;
    int32_t d = (int32_t)x[i] - (i < l ? 0 : (int32_t)x[i - l]);
    u[j] = (uint32_t)(d < 0 ? -2 * d - 1 : 2 * d);
  }
}
// Intentional fail-closed negative control: naive 16-bit wrapping subtract
// corrupts rail-to-rail [-32768, +32767] transitions (delta = +/-65535 wraps).
void ebm_delta_zigzag_naive16_wrap(const int16_t *x, size_t b, size_t m,
                                   unsigned l, uint32_t *u) {
  for (size_t j = 0; j < m; j++) {
    size_t i = b + j;
    int16_t prev = (i < l) ? 0 : x[i - l];
    int16_t d16 = (int16_t)((uint16_t)x[i] - (uint16_t)prev);
    int32_t d = (int32_t)d16;
    u[j] = (uint32_t)(d < 0 ? -2 * d - 1 : 2 * d);
  }
}
// Both encoders share one bounded byte-buffered bit writer; predictor
// arithmetic is widened to 32-bit signed integers.
typedef void (*predictor)(const int16_t *, size_t, size_t, unsigned,
                          uint32_t *);
size_t ebm_rice(const int16_t *x, size_t n, unsigned l, uint8_t *p, size_t cap,
                predictor predict) {
  size_t bit = 0, byte_pos = 0;
  uint32_t acc = 0;
  unsigned acc_bits = 0;
  if (cap > EBM_MAX_BYTES)
    cap = EBM_MAX_BYTES;
  size_t cap_bits = cap * 8;
  for (size_t b = 0; b < n; b += 32) {
#if defined(__GNUC__) || defined(__clang__)
    uint32_t u[32] __attribute__((aligned(16)));
#else
    uint32_t u[32];
#endif
    uint32_t sum = 0;
    size_t m = n - b < 32 ? n - b : 32;
    if (predict)
      predict(x, b, m, l, u);
    else
      ebm_delta_zigzag_scalar(x, b, m, l, u);
    for (size_t j = 0; j < m; j++)
      sum += u[j];
    unsigned k = 0;
    unsigned mean = (m == 32u) ? (sum >> 5) : (sum / (unsigned)m);
    for (; mean > 1u; mean >>= 1)
      k++;
    // Five bits of k, then unary quotient (zeros, one) and low k bits.
    for (size_t j = 0; j <= m; j++) {
      uint32_t v = k;
      unsigned width = 5u, zeros = 0u;
      if (j) {
        zeros = u[j - 1] >> k;
        v = 1u | (u[j - 1] << 1);
        width = k + 1u;
      }
      if (bit + (size_t)zeros + (size_t)width > cap_bits)
        return 0;
      bit += (size_t)zeros + (size_t)width;
      while (zeros > 0u) {
        unsigned room = 32u - acc_bits;
        unsigned chunk = zeros < room ? zeros : room;
        acc_bits += chunk;
        zeros -= chunk;
        while (acc_bits >= 8u) {
          p[byte_pos++] = (uint8_t)acc;
          acc >>= 8;
          acc_bits -= 8u;
        }
      }
      acc |= (v & ((1u << width) - 1u)) << acc_bits;
      acc_bits += width;
      while (acc_bits >= 8u) {
        p[byte_pos++] = (uint8_t)acc;
        acc >>= 8;
        acc_bits -= 8u;
      }
    }
  }
  if (acc_bits > 0u)
    p[byte_pos++] = (uint8_t)acc;
  return byte_pos;
}
size_t ebm_encode(unsigned c, unsigned l, const int16_t *x, size_t n,
                  uint8_t *p, size_t cap, uint8_t *o) {
  if (!x || !p || !o || !valid(c, l, n))
    return 0;
  *o = 0;
  if (c == 1)
    return ebm_rice(x, n, l, p, cap, NULL);
  if (c == 0) {
    if (cap < n * 2)
      return 0;
    for (size_t i = 0; i < n; i++) {
      p[i * 2] = (uint8_t)x[i];
      p[i * 2 + 1] = (uint8_t)((uint16_t)x[i] >> 8);
    }
    return n * 2;
  }
  if (cap < n / 2)
    return 0;
  for (size_t i = 0; i < n; i += 2) {
    unsigned a = nib(x[i], o);
    p[i / 2] = (uint8_t)(a | (nib(x[i + 1], o) << 4));
  }
  return n / 2;
}
static int get(const uint8_t *p, size_t end, size_t *bit, unsigned width) {
  if (*bit + width > end)
    return -1;
  int v = 0;
  for (unsigned i = 0; i < width; i++, (*bit)++)
    v |= ((p[*bit / 8] >> (*bit % 8)) & 1) << i;
  return v;
}
size_t ebm_decode(unsigned c, unsigned l, const uint8_t *p, size_t bytes,
                  int16_t *x, size_t cap, size_t n) {
  if (!x || !p || !valid(c, l, n) || bytes > EBM_MAX_BYTES || cap < n)
    return 0;
  if (c != 1) {
    if (bytes != (c ? n / 2 : n * 2))
      return 0;
    for (size_t i = 0; i < n; i++)
      x[i] = (int16_t)(c ? signed_bits((p[i / 2] >> (4 * (i % 2))) & 15, 8)
                         : signed_bits(p[i * 2] | (p[i * 2 + 1] << 8), 32768));
    return n;
  }
  size_t bit = 0, end = bytes * 8;
  int k = 0;
  for (size_t i = 0; i < n; i++) {
    if (!(i % 32)) {
      k = get(p, end, &bit, 5);
      if (k < 0 || k > 16)
        return 0;
    }
    int q = 0, t;
    while ((t = get(p, end, &bit, 1)) == 0)
      if (++q > (131070 >> k))
        return 0;
    int r = get(p, end, &bit, (unsigned)k);
    if (t < 0 || r < 0)
      return 0;
    int u = (q << k) | r;
    int y = (i < l ? 0 : x[i - l]) + ((u & 1) ? -(u / 2) - 1 : u / 2);
    if (y < INT16_MIN || y > INT16_MAX)
      return 0;
    x[i] = (int16_t)y;
  }
  if ((bit + 7) / 8 != bytes || get(p, end, &bit, (unsigned)(end - bit)) != 0)
    return 0;
  return n;
}
