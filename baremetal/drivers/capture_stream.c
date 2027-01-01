/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "capture_stream.h"
#include "codec_pie_s3.h"
#include "crc32c.h"
#include "usb_packets.h"

#if defined(EBM_HOST)
void flush(void);
#endif

static u32 packed[77u * EBM_CAPTURE_MAX / 32u / 4u]; /* 32 samples never need more than 77 bytes */

/* The wire is little-endian, like every chip this runs on. */
static int frame(ebm_capture_t *c, u32 flags, u32 codec, u32 n, const u8 *payload, u32 bytes)
{
    u32 h[7] = { 0x314d4245u, 1u | flags << 8 | codec << 16, c->frames + c->dropped, 0u, n, bytes, 0u }; /* "EBM1" */
    const u8 *head = (const u8 *)h;
    h[6] = ~ebm_crc32c(ebm_crc32c(0xffffffffu, head, 24u), payload, bytes);
    c->failed = !ebm_usb_write(head, sizeof h, 0) || !ebm_usb_write(payload, bytes, 1);
    return !c->failed;
}

void ebm_capture_start(ebm_capture_t *c)
{
    c->samples = 0u;
    c->frames = c->dropped = 0u;
    c->failed = 0;
    ebm_codec_pie_enable();
    ebm_crc32c_init();
    flush(); /* what put() still holds */
}

int ebm_capture_send(ebm_capture_t *c, u32 codec, u32 lanes, const i16 *x, u32 n)
{
    const u8 *payload = (const u8 *)x;
    u32 bytes = 2u * n;
    if (c->failed || codec > EBM_DELTA_RICE || lanes - 1u > 1u || !x || !n || n > EBM_CAPTURE_MAX || n % lanes)
        return 0;
    if (codec == EBM_DELTA_RICE) {
        payload = (const u8 *)packed;
        bytes = (u32)ebm_rice_encode(lanes, x, n, (u8 *)packed, sizeof packed);
    }
    if (!frame(c, lanes == 2u ? 4u : 0u, codec, n, payload, bytes)) return 0;
    ++c->frames;
    c->samples += n;
    return 1;
}

int ebm_capture_finish(ebm_capture_t *c, int ok)
{
    ok = ok && !c->failed && !c->dropped;
    const u32 close[7] = { (u32)c->samples, (u32)(c->samples >> 32), c->frames, 0u, c->dropped, 0u, (u32)ok };
    return !c->failed && frame(c, 1u, 0u, 0u, (const u8 *)close, 25u) && ebm_usb_drain() && ok;
}
