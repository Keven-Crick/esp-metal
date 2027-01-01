/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Lossless captures over the ESP32-S3 OTG controller, for host/otg_capture.py. RAM only.
 *
 *   esptool --chip esp32s3 --port PORT --no-stub --after no-reset load-ram build/ebm_s3_otg_stream_ram.bin
 *   python3 host/otg_capture.py --serial MAC --codec raw --seconds 10 -o capture.ebm
 *
 * PORT disappears two seconds after the start and is back about 15 seconds later at the latest, in the ROM loader.
 * Close every program that has it open, or its number changes.
 *
 * Commands, one letter in a packet of its own:
 *   R  capture raw samples        C  capture compressed samples
 *   S  end the capture            Q  give the port back now
 *   H  hang, to see the watchdog bring the port back after about 20 seconds, with the program in flash running */
#include "capture_stream.h"
#include "dwc2_otg_s3.h"

#define SECONDS 15u
#define N       EBM_CAPTURE_MAX
#define BLOCKS  4u

static i16 g_x[BLOCKS][N] __attribute__((aligned(16)));

/* Compresses about as well as a 12-bit ADC: a slow triangle with three bits of noise. The blocks repeat seamlessly. */
static void make_samples(void)
{
    u32 s = 1u;
    for (u32 i = 0u; i < BLOCKS * N; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        g_x[i / N][i % N] = (i16)(1024u + (i < BLOCKS * N / 2u ? i : BLOCKS * N - i) + (s & 7u));
    }
}

/* Until the next command, or until just enough time is left to finish. */
static void stream(u32 codec)
{
    static ebm_capture_t c;
    u32 t0 = ebm_otg_ms(), k = 0u;
    int ok = 1;
    ebm_otg_begin();
    ebm_capture_start(&c);
    while (ok && !ebm_otg_command() && ebm_otg_ms() < (SECONDS - 1u) * 1000u)
        ok = ebm_capture_send(&c, codec, 1u, g_x[k++ % BLOCKS], N);
    (void)ebm_capture_finish(&c, ok);
    ebm_otg_stats.ms = ebm_otg_ms() - t0;
}

int main(void)
{
    make_samples();
    delay_us(2000000u); /* esptool still has the port open when it starts this program */
    if (!ebm_otg_open(SECONDS)) {
        send_log();
        for (;;) {
            line("otg_failed", 1u);
            delay_us(1000000u);
        }
    }
    while (ebm_otg_poll()) {
        u32 c = ebm_otg_command();
        if (c == 'R') stream(EBM_RAW);
        else if (c == 'C') stream(EBM_DELTA_RICE);
        else if (c == 'Q') break;
        else if (c == 'H') for (;;) (void)cycles();
    }
    ebm_otg_close();
}
