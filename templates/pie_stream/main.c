/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Samples go through the vector unit of the ESP32-S3 and then over USB to the PC, without loss. Put your own source
 * into fill(). "make record" starts the program, saves what it sends and checks every block. */
#include "capture_stream.h"
#include "pie_kernels.h"

#define N      512u                         /* samples per block */
#define BLOCKS 512u
#define LOUD   (1000 * 1000 * (i64)N)       /* energy of a block with a level of 1,000 */
#define VECTOR __attribute__((aligned(16))) /* the vector unit loads 16 bytes at a time */

static i16 x[N] VECTOR, window[N] VECTOR;
static ebm_capture_t usb;

/* Your samples. These are silent at first, and then a tone that rises. */
static void fill(void)
{
    static i32 time = -50000;
    static u32 phase;
    for (u32 i = 0; i < N; i++) {
        if (++time > 0) phase += (u32)time << 9;
        i32 p = (i32)phase >> 16;                           /* one turn is -32768 to 32767 */
        x[i] = (i16)(p * (32768 - (p < 0 ? -p : p)) >> 14); /* a parabola, almost a sine */
    }
}

int main(void)
{
    command('G');     /* wait for the PC. A newly connected port echoes the G of our own prompt, */
    delay_us(100000); /* so give the PC time to set it up */
    send_log();

    ebm_pie_dsp_enable();
    for (u32 i = 0; i < N; i++) {
        i32 d = 2 * (i32)i + 1 - (i32)N;
        window[i] = (i16)(32767 - (d * d >> 3)); /* fades every block in and out */
    }

    do fill(); while (ebm_pie_dot_i16(x, x, N) < LOUD); /* wait for a signal, like the trigger of an oscilloscope */

    int ok = 1;
    ebm_capture_start(&usb);
    for (u32 block = 0; ok && block < BLOCKS; block++) {
        ebm_pie_window_q15(x, window, x, N);
        ok = ebm_capture_send(&usb, EBM_DELTA_RICE, 1, x, N); /* returns when the port has taken the block */
        fill();
    }
    ebm_capture_finish(&usb, ok);
    return 0; /* and print nothing more: the recording ends here */
}
