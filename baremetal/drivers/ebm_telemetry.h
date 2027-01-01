/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Non-blocking EBM1 v1 CRC-32C telemetry framer and canonical WHO1 emitter.
 * Produces frames verified offline by host/ebm_stream.py without blocking for ACK bytes. */
#ifndef EBM_TELEMETRY_H
#define EBM_TELEMETRY_H

#include "ebm_types.h"

typedef void (*ebm_byte_sink_t)(void *ctx, u8 byte);

typedef struct {
    ebm_byte_sink_t sink;
    void *ctx;
    u32 emitted_frames;
    u32 total_samples;
    u32 closed;
} ebm_stream_out_t;

/* Pure C99 Castagnoli CRC-32C update (polynomial 0x82F63B78). */
u32 ebm_crc32c_update(u32 crc, const u8 *buf, u32 len);

/* Initialize non-blocking EBM1 v1 stream emitter. */
void ebm_stream_init(ebm_stream_out_t *st, ebm_byte_sink_t sink, void *ctx);

/* Emit one EBM1 v1 raw 16-bit data frame (codec=0, flags=0, sample_count 1..512). */
int ebm_stream_emit_i16(ebm_stream_out_t *st, const i16 *samples, u32 sample_count);

/* Emit one EBM1 v1 pre-encoded data frame (codec 0/1/2, flags 0 or 4, arbitrary payload).
 * Build with -DEBM_STREAM_ENCODED to use it. */
#ifdef EBM_STREAM_ENCODED
int ebm_stream_emit_encoded(ebm_stream_out_t *st, u8 codec, u8 flags,
                            u32 sample_count, const u8 *payload, u32 payload_bytes);
#endif

/* Emit EBM1 v1 CLOSE frame (flags=1, finalized_ok=1, dropped=0). */
int ebm_stream_close(ebm_stream_out_t *st, int finalized_ok);

#if defined(S3) || defined(C3) || defined(C5) || defined(LX6)
/* Emit canonical WHO1 JSON matching targets/<chip>.json (passes host/bench.py whoami --json). */
void ebm_emit_who1(const char *firmware_id, u32 psram_bytes, int rx_experimental);
#endif

#if !defined(EBM_HOST)
/* Convenience byte sink forwarding directly to core/serial.c put(). */
void ebm_serial_sink(void *ctx, u8 byte);
#endif

#endif
