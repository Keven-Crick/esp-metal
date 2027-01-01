/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Lossless sample capture over the ESP32-S3 USB Serial/JTAG port: samples in, EBM1 frames out, for
 * host/ebm_stream.py. Nothing else may print between ebm_capture_start and ebm_capture_finish. */
#ifndef EBM_CAPTURE_STREAM_H
#define EBM_CAPTURE_STREAM_H

#include "ebm_codec.h"
#include "ebm_types.h"

/* Samples per frame. Use 512 for EBM_DELTA_RICE: encoding more can take longer than the time between two packets
 * (see usb_packets.h), and the port then runs dry after every frame. */
#define EBM_CAPTURE_MAX 1024u

typedef struct {
    u64 samples;
    u32 frames;  /* sent so far */
    u32 dropped; /* frames lost before they could be sent: count them here and in samples, and the host
                    rejects the capture */
    int failed;  /* the host stopped reading */
} ebm_capture_t;

void ebm_capture_start(ebm_capture_t *c);

/* Send n samples (1 to EBM_CAPTURE_MAX, a multiple of lanes) as one frame with codec EBM_RAW or EBM_DELTA_RICE.
 * Waits until the port has the whole frame, then x may be reused. EBM_DELTA_RICE is fastest if x is 16-byte
 * aligned. Returns 0 on bad arguments or if the host has stopped reading. */
int ebm_capture_send(ebm_capture_t *c, u32 codec, u32 lanes, const i16 *x, u32 n);

/* Send the close record and wait until the host has everything. ok = 0 marks the capture as incomplete. Returns
 * 1 if a complete capture was delivered. */
int ebm_capture_finish(ebm_capture_t *c, int ok);

#endif
