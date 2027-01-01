/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* An endless zoom into the Mandelbrot set, as text, on both cores of the classic ESP32. The line below each picture
 * says how long one core and two cores took. To share your own work between them, replace draw(). */
#include "cpu1_rt.h"
#include "split_bank.h"

#define WIDTH  78
#define HEIGHT 22
#define LIMIT  250                      /* rounds per character */
#define FIX(x) ((i32)((x) * (1 << 25))) /* a fixed-point number, worked out by the compiler */

static char picture[HEIGHT][WIDTH + 1];
static i32 scale; /* distance between two characters */

/* The work: every step-th row, beginning with row first. */
static void draw(i32 first, i32 step)
{
    for (i32 row = first; row < HEIGHT; row += step)
        for (i32 column = 0; column < WIDTH; column++) {
            i32 a = FIX(-1.78644) + (column - 20) * scale, b = (2 * row + 1 - HEIGHT) * scale;
            i32 x = 0, y = 0, xx = 0, yy = 0, n = 0;
            for (; n < LIMIT && xx + yy < FIX(4); n++) {
                y = (i32)((i64)x * y >> 24) + b;
                x = xx - yy + a;
                xx = (i32)((i64)x * x >> 25);
                yy = (i32)((i64)y * y >> 25);
            }
            picture[row][column] = n == LIMIT ? '#' : " .:-=+*%@"[32 - __builtin_clz((u32)n)];
        }
}

/* 1 while core 1 has work. The barriers let a core that sees a new value also see all that was written before it. */
static volatile u32 busy;
static void set_busy(u32 value) { ebm_memw(); busy = value; }
static void wait_for_busy(u32 value) { while (busy != value) {} ebm_memw(); }

/* Core 1. EBM_SRAM0 is all it takes: this function and its own copy of draw() go into the second code bank. Delete
 * the word and compare the times: both cores then fetch their code from one bank and keep waiting for each other. */
EBM_SRAM0 static void core1(void)
{
    for (;;) {
        wait_for_busy(1);
        draw(1, 2);
        set_busy(0);
    }
}

int main(void)
{
    send_log();
    if (!ebm_cpu1_start(core1)) { text("core 1 did not start"); newline(); halt(); }
    for (u32 frame = 0;; frame = (frame + 1) % 30) {
        /* The set contains small copies of itself. After 30 steps, one of them looks like the first picture. */
        scale = frame ? scale - scale / 8 : FIX(0.0545);
        u32 start = cycles();
        draw(0, 1); /* all rows */
        u32 one = cycles() - start;
        set_busy(1); /* core 1 draws the odd rows */
        draw(0, 2);  /* and this core the even ones */
        wait_for_busy(0);
        u32 two = cycles() - start - one;

        text(frame ? "\033[H" : "\033[2J\033[H"); /* to the top left corner, and clear the terminal once per round */
        for (u32 row = 0; row < HEIGHT; row++) { text(picture[row]); newline(); }
        text("one core "); number(one / CPU_MHZ);
        text(" us, two cores "); number(two / CPU_MHZ); text(" us  ");
    }
}
