// SPDX-License-Identifier: MIT OR Apache-2.0
#ifndef EBM_USB_H
#define EBM_USB_H
#include "ebm_codec.h"
#include <string.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { EBM_CLOSE = 1, EBM_OVERFLOW = 2, EBM_IQ = 4, EBM_HEADER = 28 };
typedef struct {
  uint64_t total_producer_samples, total_emitted_frames, total_dropped_frames;
  uint32_t pending;
  uint8_t closed;
} ebm_producer;
// Single writer, initialized to zero. Reserve BEFORE admission to the
// transport.
static inline int ebm_begin(ebm_producer *s, uint32_t n, uint64_t *seq_id) {
  if (!s || !seq_id || s->pending || s->closed || !n || n > EBM_MAX_SAMPLES ||
      UINT64_MAX - s->total_producer_samples < n)
    return 0;
  *seq_id = s->total_emitted_frames + s->total_dropped_frames;
  s->pending = n;
  s->total_producer_samples += n;
  return 1;
}
static inline int ebm_commit(ebm_producer *s, int emitted) {
  if (!s || !s->pending)
    return 0;
  if (emitted)
    s->total_emitted_frames++;
  else
    s->total_dropped_frames++;
  s->pending = 0;
  return 1;
}
static inline void ebm_le(uint8_t *p, uint64_t v, unsigned n) {
  while (n--) {
    *p++ = (uint8_t)v;
    v >>= 8;
  }
}
static inline uint32_t ebm_crc_update(uint32_t c, const uint8_t *p, size_t n) {
  while (n--) {
    c ^= *p++;
    for (int j = 0; j < 8; j++)
      c = (c >> 1) ^ ((0u - (c & 1u)) & 0x82f63b78u);
  }
  return c;
}
// Payload already at p+28. CRC excludes only the CRC field.
static inline size_t ebm_header(uint8_t *p, uint64_t seq, uint32_t n,
                                unsigned codec, unsigned flags, size_t bytes) {
  memcpy(p, "EBM1", 4);
  p[4] = 1;
  p[5] = flags;
  p[6] = codec;
  p[7] = 0;
  ebm_le(p + 8, seq, 8);
  ebm_le(p + 16, n, 4);
  ebm_le(p + 20, bytes, 4);
  ebm_le(p + 24,
         ~ebm_crc_update(ebm_crc_update(UINT32_MAX, p, 24), p + 28, bytes), 4);
  return bytes + 28;
}
static inline size_t ebm_frame(const ebm_producer *s, uint8_t *p, size_t cap,
                               unsigned codec, unsigned flags, size_t bytes) {
  if (!s || !s->pending || !p || !bytes || bytes > EBM_MAX_BYTES ||
      cap < 28 + bytes || codec > EBM_PACK4_IQ || (flags & ~6u) ||
      ((flags & EBM_IQ) && (s->pending & 1)))
    return 0;
  if (codec == EBM_PACK4_IQ) {
    if (!(flags & EBM_IQ) || bytes != s->pending / 2)
      return 0;
  } else if ((flags & EBM_OVERFLOW) ||
             (codec == EBM_RAW && bytes != 2 * s->pending))
    return 0;
  return ebm_header(p, s->total_emitted_frames + s->total_dropped_frames,
                    s->pending, codec, flags, bytes);
}
static inline size_t ebm_close(ebm_producer *s, uint8_t *p, size_t cap,
                               int finalized_ok) {
  if (!s || s->pending || s->closed || !p || cap < 53)
    return 0;
  ebm_le(p + 28, s->total_producer_samples, 8);
  ebm_le(p + 36, s->total_emitted_frames, 8);
  ebm_le(p + 44, s->total_dropped_frames, 8);
  p[52] = (finalized_ok && !s->total_dropped_frames) ? 1 : 0;
  s->closed = 1;
  return ebm_header(p, s->total_emitted_frames + s->total_dropped_frames, 0, 0,
                    EBM_CLOSE, 25);
}
// Only data endpoint operations. No bus reset, pad, PHY or disconnect hooks.
typedef struct {
  void *ctx;
  uint32_t (*read)(void *, unsigned);
  void (*write)(void *, unsigned, uint32_t);
} ebm_mmio;
extern const uint8_t ebm_s3_config[32];
size_t ebm_s3_in(ebm_mmio io, const uint8_t *p, size_t n);
int ebm_s3_arm_out(ebm_mmio io);
int ebm_s3_out(ebm_mmio io, uint32_t rx_status, uint8_t *p, size_t cap);
typedef int (*ebm_submit)(void *, const uint8_t *, size_t);
#define EBM_JTAG_PACKET 63u /* bytes per packet, see usb_jtag_bulk.c */
size_t ebm_jtag_send(ebm_submit try_packet, void *ctx, const uint8_t *p,
                     size_t n);
typedef struct {
  const uint8_t *base;
  size_t bytes;
} ebm_span;
typedef struct {
  const uint8_t *base;
  uint16_t bytes;
  uint8_t packet_end, frame_end;
} ebm_dma_piece;
size_t ebm_p4_sg(const ebm_span *v, size_t count, ebm_dma_piece *dst,
                 size_t cap);
#ifdef __cplusplus
}
#endif
#endif
