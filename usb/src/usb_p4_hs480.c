// SPDX-License-Identifier: MIT OR Apache-2.0
// ESP32-P4: host-tested & cross-compiled only; pending live silicon throughput
// benchmark.
#include "ebm_usb.h"
// Software DMA plan. Never terminate a USB packet just because a span ended.
size_t ebm_p4_sg(const ebm_span *v, size_t count, ebm_dma_piece *dst,
                 size_t cap) {
  if (!v || !dst)
    return 0;
  size_t used = 0, left = 512;
  for (size_t i = 0; i < count; i++) {
    if (!v[i].base || !v[i].bytes)
      return 0;
    size_t pos = 0;
    while (pos < v[i].bytes) {
      if (used == cap)
        return 0;
      size_t take = v[i].bytes - pos;
      if (take > left)
        take = left;
      int last = i == count - 1 && pos + take == v[i].bytes;
      dst[used++] = (ebm_dma_piece){v[i].base + pos, (uint16_t)take,
                                    last || take == left, last};
      pos += take;
      left -= take;
      if (!left)
        left = 512;
    }
  }
  return used;
}
