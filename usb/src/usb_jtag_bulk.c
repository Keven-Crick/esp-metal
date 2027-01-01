// SPDX-License-Identifier: MIT OR Apache-2.0
// ESP32-C6/C3/C5/H2: host-tested & cross-compiled only; pending live silicon
// throughput benchmark.
#include "ebm_usb.h"
// Callback reserves a complete EP1 packet, writes directly from source and
// commits WR_DONE (including a short tail), or returns zero without consuming.
// The port would hold 64 bytes. But a full packet does not end the host's
// transfer, so the host asks again within 3.4 us. The next packet is late then,
// and the host can stay away for half a millisecond. Measured on an ESP32-S3,
// see baremetal/drivers/usb_packets.h.
size_t ebm_jtag_send(ebm_submit submit, void *ctx, const uint8_t *p, size_t n) {
  if (!submit || !p)
    return 0;
  size_t i = 0;
  while (i < n) {
    size_t len = n - i > EBM_JTAG_PACKET ? EBM_JTAG_PACKET : n - i;
    if (submit(ctx, p + i, len) != 1)
      break;
    i += len;
  }
  return i;
}
