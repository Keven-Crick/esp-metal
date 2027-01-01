// SPDX-License-Identifier: MIT OR Apache-2.0
// ESP32-S3: host-tested & cross-compiled only; pending live silicon throughput
// benchmark.
#include "ebm_usb.h"
// One vendor interface; EP1 both ways. Board supplies EP0 and device identity.
const uint8_t ebm_s3_config[32] = {9,  2, 32, 0,   1, 1, 0, 128, 50, 9,   4,
                                   0,  0, 2,  255, 0, 0, 0, 7,   5,  129, 2,
                                   64, 0, 0,  7,   5, 1, 2, 64,  0,  0};
enum {
  IN_CTL = 0x920,
  IN_SIZE = 0x930,
  IN_SPACE = 0x938,
  OUT_CTL = 0xb20,
  OUT_SIZE = 0xb30,
  RX = 0x1000,
  TX = 0x2000
};
// Dedicated FIFO 1; endpoint active, bulk, MPS 64. Caller owns completion IRQs.
static int arm(ebm_mmio io, unsigned ctl, unsigned size, unsigned n) {
  if (!io.read || !io.write)
    return 0;
  uint32_t c = io.read(io.ctx, ctl);
  if ((c & 0x802c87ffu) != 0x88040u ||
      (ctl == IN_CTL && (c & 0x3c00000u) != 0x400000u))
    return 0;
  io.write(io.ctx, size, (1u << 19) | n);
  io.write(io.ctx, ctl, c | 0x84000000u);
  return 1;
}
size_t ebm_s3_in(ebm_mmio io, const uint8_t *p, size_t n) {
  if (n > 64)
    n = 64;
  if (!p || !n || !io.read ||
      (io.read(io.ctx, IN_SPACE) & 65535) < (n + 3) / 4 ||
      !arm(io, IN_CTL, IN_SIZE, n))
    return 0;
  for (size_t i = 0; i < n; i += 4) {
    uint32_t word = 0;
    for (unsigned j = 0; j < 4 && i + j < n; j++)
      word |= (uint32_t)p[i + j] << (8 * j);
    io.write(io.ctx, TX, word);
  }
  return n;
}
int ebm_s3_arm_out(ebm_mmio io) { return arm(io, OUT_CTL, OUT_SIZE, 64); }
// Dispatch a popped GRXSTSP for EP1 OUT data. Drain even on insufficient space.
int ebm_s3_out(ebm_mmio io, uint32_t status, uint8_t *p, size_t cap) {
  unsigned n = (status >> 4) & 2047;
  if (!io.read || (status & 15) != 1 || ((status >> 17) & 15) != 2)
    return -1;
  int ok = p && n <= 64 && n <= cap;
  for (unsigned i = 0; i < n; i += 4) {
    uint32_t w = io.read(io.ctx, RX);
    if (ok)
      for (unsigned j = 0; j < 4 && i + j < n; j++)
        p[i + j] = w >> (8 * j);
  }
  return ok ? (int)n : -1;
}
