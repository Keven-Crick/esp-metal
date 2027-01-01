// SPDX-License-Identifier: MIT OR Apache-2.0
#include "ebm_usb.h"
#include <assert.h>
#include <stdio.h>
static uint32_t regs[2049];
static uint32_t rd(void *ctx, unsigned r) { return ((uint32_t *)ctx)[r / 4]; }
static void wr(void *ctx, unsigned r, uint32_t w) {
  assert(r == 0x920 || r == 0x930 || r == 0xb20 || r == 0xb30 || r == 0x2000);
  ((uint32_t *)ctx)[r / 4] = w;
}
static uint8_t buf[8192], alt[8192];
static int packet(void *ctx, const uint8_t *p, size_t n) {
  size_t *pos = ctx;
  assert(p == buf + *pos && n == (*pos == 126 ? 3 : 63));
  *pos += n;
  return 1;
}
static void transport(void) {
  ebm_mmio io = {regs, rd, wr};
  regs[0x920 / 4] = 0x488040;
  regs[0xb20 / 4] = 0x88040;
  regs[0x938 / 4] = 16;
  buf[4] = 57;
  assert(ebm_s3_config[20] == 129 && ebm_s3_config[27] == 1);
  assert(ebm_s3_in(io, buf, 5) == 5 && regs[2048] == 57 &&
         regs[0x930 / 4] == 0x80005);
  assert(!ebm_s3_in(io, buf, 64));
  assert(ebm_s3_arm_out(io));
  regs[1024] = 0x12345678;
  assert(ebm_s3_out(io, 0x40031, buf, 3) == 3 && buf[2] == 0x34);
  assert(ebm_s3_out(io, 0x40031, buf, 2) < 0);
  size_t pos = 0;
  assert(ebm_jtag_send(packet, &pos, buf, 129) == 129 && pos == 129);
  ebm_span v[] = {{buf, 28}, {alt, 997}};
  ebm_dma_piece d[4];
  assert(!ebm_p4_sg(v, 2, d, 3));
  assert(ebm_p4_sg(v, 2, d, 4) == 4 && !d[0].packet_end && d[1].bytes == 484 &&
         d[1].packet_end && d[2].bytes == 512 && d[3].base == alt + 996 &&
         d[3].bytes == 1 && d[3].frame_end);
  puts("FIFO, JTAG, SG boundaries passed");
}
// Quantized 32-phase sinusoid. Sum twelve bins for a multicarrier stressor.
static int wave(unsigned a) {
  static const int t[] = {0, 25, 49, 71, 90, 106, 117, 125, 127};
  unsigned i = a & 15;
  return (a & 16 ? -1 : 1) * t[i > 8 ? 16 - i : i];
}
int main(void) {
  transport();
  assert(~ebm_crc_update(UINT32_MAX, (const uint8_t *)"123456789", 9) ==
         0xe3069283u);
  static int16_t x[1026] __attribute__((aligned(16))), y[1026];
  uint8_t o, z;
  uint32_t r = 19;
  ebm_producer s = {0};
  uint64_t seq;
  FILE *f = fopen("vectors.ebm", "wb");
  assert(f);
  const char *names[] = {"sine8",   "chirp16", "LTE-like", "noise16",
                         "rails16", "SAR12",   "pack4"};
  for (unsigned a = 0; a < 7; a++) {
    unsigned l = a == 5 ? 1 : 2, n = a == 5 ? 1025 : 1026;
    for (unsigned i = 0; i < n; i++) {
      unsigned t = i / 2, ph = (i & 1) * 8;
      r = r * 1664525u + 1013904223u;
      int v = 0;
      switch (a) {
      case 0:
        v = wave(t + ph);
        break;
      case 1:
        v = 240 * wave(t * t / 64 + ph);
        break;
      case 2:
        for (unsigned j = 1; j <= 12; j++)
          v += 16 * wave(j * t + j * j + ph);
        break;
      case 3:
        v = (int)(r >> 16) - 32768;
        break;
      case 4:
        v = ((t + i) & 1) ? 32767 : -32768;
        break;
      case 5:
        v = 2048 + 16 * wave(i / 8) + (int)(r % 7) - 3;
        break;
      default:
        v = (int)(i % 16) - 8;
      }
      x[i] = v;
    }
    for (unsigned c = 0; c <= 2; c += (a == 6 ? 2 : 1)) {
      if (a != 6 && c == 2)
        break;
      size_t b = ebm_encode(c, l, x, n, buf + 28, sizeof buf - 28, &o);
      assert(b && !o && ebm_encode_pie(c, l, x, n, alt, sizeof alt, &z) == b &&
             !z && !memcmp(buf + 28, alt, b));
      assert(ebm_decode(c, l, alt, b, y, n, n) == n && !memcmp(x, y, 2 * n));
      assert(!ebm_decode(c, l, alt, b - 1, y, n, n));
      assert(ebm_begin(&s, n, &seq) && seq == 2 * a + (c != 0));
      size_t len = ebm_frame(&s, buf, sizeof buf, c, l == 2 ? 4 : 0, b);
      assert(len == 28 + b && fwrite(buf, 1, len, f) == len &&
             ebm_commit(&s, 1));
      if (c)
        printf("%s raw=%u encoded=%zu\n", names[a], 2 * n, b);
    }
  }
  assert(ebm_close(&s, buf, sizeof buf, 1) == 53 &&
         fwrite(buf, 1, 53, f) == 53 && !fclose(f));
  assert(!ebm_begin(&s, 1, &seq));
  x[0] = -9;
  x[1] = 8;
  assert(ebm_encode(2, 2, x, 2, buf, 1, &o) == 1 && o && buf[0] == 0x78);
  assert(!ebm_encode(1, 1, x, 2, buf, 0, &o));
  assert(!ebm_decode(2, 2, buf, 1, y, 0, 2));
  assert(!ebm_encode(3, 1, x, 2, buf, 8, &o));
  assert(!ebm_encode(2, 2, x, 1, buf, 8, &o));
  s = (ebm_producer){0};
  assert(ebm_begin(&s, 7, &seq) && !ebm_close(&s, buf, 53, 1) &&
         ebm_commit(&s, 0) && ebm_begin(&s, 3, &seq) && seq == 1 &&
         s.total_producer_samples == 10 && s.total_dropped_frames == 1);
  assert(ebm_commit(&s, 1) && ebm_close(&s, buf, 53, 1) == 53);
  assert(buf[44] == 1 && buf[52] == 0);
  s = (ebm_producer){0};
  assert(ebm_close(&s, buf, 53, 7) == 53 && buf[52] == 1);
  puts("C bounds, clipping, pre-drop accounting passed");
  return 0;
}
