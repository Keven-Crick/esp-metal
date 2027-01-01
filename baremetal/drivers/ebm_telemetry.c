/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Non-blocking EBM1 v1 CRC-32C telemetry framer and WHO1 helper. */
#include "ebm_telemetry.h"

static void put_le32(u8 *dst, u32 v)
{
    dst[0] = (u8)(v & 0xffu);
    dst[1] = (u8)((v >> 8) & 0xffu);
    dst[2] = (u8)((v >> 16) & 0xffu);
    dst[3] = (u8)((v >> 24) & 0xffu);
}

static void put_le64_u32(u8 *dst, u32 lo)
{
    put_le32(dst, lo);
    put_le32(dst + 4u, 0u);
}

u32 ebm_crc32c_update(u32 crc, const u8 *buf, u32 len)
{
    for (u32 i = 0u; i < len; ++i) {
        crc ^= (u32)buf[i];
        for (u32 bit = 0u; bit < 8u; ++bit) {
            crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0x82f63b78u);
        }
    }
    return crc;
}

void ebm_stream_init(ebm_stream_out_t *st, ebm_byte_sink_t sink, void *ctx)
{
    if (!st) return;
    st->sink = sink;
    st->ctx = ctx;
    st->emitted_frames = 0u;
    st->total_samples = 0u;
    st->closed = 0u;
}

int ebm_stream_emit_i16(ebm_stream_out_t *st, const i16 *samples, u32 sample_count)
{
    if (!st || !st->sink || st->closed || !samples || sample_count == 0u || sample_count > 512u) {
        return 0;
    }
    u8 hdr[28];
    u32 byte_len = sample_count * 2u;
    hdr[0] = 'E';
    hdr[1] = 'B';
    hdr[2] = 'M';
    hdr[3] = '1';
    hdr[4] = 1u; /* version */
    hdr[5] = 0u; /* flags: data */
    hdr[6] = 0u; /* codec: raw 16-bit */
    hdr[7] = 0u;
    put_le64_u32(hdr + 8u, st->emitted_frames);
    put_le32(hdr + 16u, sample_count);
    put_le32(hdr + 20u, byte_len);

    u32 c = ebm_crc32c_update(0xffffffffu, hdr, 24u);
    for (u32 i = 0u; i < sample_count; ++i) {
        u16 u = (u16)samples[i];
        u8 pair[2] = { (u8)(u & 0xffu), (u8)(u >> 8) };
        c = ebm_crc32c_update(c, pair, 2u);
    }
    put_le32(hdr + 24u, ~c);

    for (u32 i = 0u; i < 28u; ++i) st->sink(st->ctx, hdr[i]);
    for (u32 i = 0u; i < sample_count; ++i) {
        u16 u = (u16)samples[i];
        st->sink(st->ctx, (u8)(u & 0xffu));
        st->sink(st->ctx, (u8)(u >> 8));
    }

    st->emitted_frames++;
    st->total_samples += sample_count;
    return 1;
}

#ifdef EBM_STREAM_ENCODED
/* Built only where it is used. A second caller of the static helpers changes how GCC compiles the
 * rest of this file, and with it the hash of every silicon-verified image that links it. */
int ebm_stream_emit_encoded(ebm_stream_out_t *st, u8 codec, u8 flags,
                            u32 sample_count, const u8 *payload, u32 payload_bytes)
{
    if (!st || !st->sink || st->closed || !payload || sample_count == 0u ||
        payload_bytes == 0u || payload_bytes > 262144u) {
        return 0;
    }
    u8 hdr[28];
    hdr[0] = 'E';
    hdr[1] = 'B';
    hdr[2] = 'M';
    hdr[3] = '1';
    hdr[4] = 1u;
    hdr[5] = flags;
    hdr[6] = codec;
    hdr[7] = 0u;
    put_le64_u32(hdr + 8u, st->emitted_frames);
    put_le32(hdr + 16u, sample_count);
    put_le32(hdr + 20u, payload_bytes);

    u32 c = ebm_crc32c_update(0xffffffffu, hdr, 24u);
    c = ebm_crc32c_update(c, payload, payload_bytes);
    put_le32(hdr + 24u, ~c);

    for (u32 i = 0u; i < 28u; ++i) st->sink(st->ctx, hdr[i]);
    for (u32 i = 0u; i < payload_bytes; ++i) st->sink(st->ctx, payload[i]);

    st->emitted_frames++;
    st->total_samples += sample_count;
    return 1;
}
#endif

int ebm_stream_close(ebm_stream_out_t *st, int finalized_ok)
{
    if (!st || !st->sink || st->closed) return 0;
    u8 hdr[28];
    u8 body[25];
    for (u32 i = 0u; i < 25u; ++i) body[i] = 0u;

    hdr[0] = 'E';
    hdr[1] = 'B';
    hdr[2] = 'M';
    hdr[3] = '1';
    hdr[4] = 1u; /* version */
    hdr[5] = 1u; /* flags: EBM_CLOSE */
    hdr[6] = 0u; /* codec */
    hdr[7] = 0u;
    put_le64_u32(hdr + 8u, st->emitted_frames);
    put_le32(hdr + 16u, 0u);
    put_le32(hdr + 20u, 25u);

    put_le64_u32(body + 0u, st->total_samples);
    put_le64_u32(body + 8u, st->emitted_frames);
    put_le64_u32(body + 16u, 0u); /* dropped_frames */
    body[24] = finalized_ok ? 1u : 0u;

    u32 c = ebm_crc32c_update(0xffffffffu, hdr, 24u);
    c = ebm_crc32c_update(c, body, 25u);
    put_le32(hdr + 24u, ~c);

    for (u32 i = 0u; i < 28u; ++i) st->sink(st->ctx, hdr[i]);
    for (u32 i = 0u; i < 25u; ++i) st->sink(st->ctx, body[i]);
    st->closed = 1u;
    return 1;
}

#if !defined(EBM_HOST)
void ebm_serial_sink(void *ctx, u8 byte)
{
    (void)ctx;
    put(byte);
}
#endif

#if defined(S3) || defined(C3) || defined(C5) || defined(LX6)
#if defined(EBM_HOST)
extern void text(const char *);
extern void number(u32);
extern void newline(void);
extern u32 flash_bytes(void);
#endif

void ebm_emit_who1(const char *firmware_id, u32 psram_bytes, int rx_experimental)
{
    text("WHO1 {\"schema_version\":1,\"chip\":\"esp32");
#if defined(S3)
    text("s3\",\"rev\":\"0.2");
#elif defined(C3)
    text("c3\",\"rev\":\"0.4");
#elif defined(C5)
    text("c5\",\"rev\":\"1.0");
#else
    text("\",\"rev\":\"unknown");
#endif
    text("\",\"flash_bytes\":");
    number(flash_bytes()); /* 0 if the flash did not say: hosts reject that */
    text(",\"psram_bytes\":");
    number(psram_bytes);
    text(",\"capabilities\":{\"silicon_verified\":[],\"experimental\":[");
    if (rx_experimental) text("\"rx\"");
    text("]},\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":0,\"usb_mode\":\"");
#if defined(LX6)
    text("UART");
#else
    text("Serial-JTAG");
#endif
    text("\",\"firmware_id\":\"");
    text(firmware_id);
    text("\",\"sdk_version\":\"none\"}");
    newline();
}
#endif
