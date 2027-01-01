/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The benchmark of examples/bench_fir64_usb on a PC. This makes a stream with the file that both chip programs share, and with the filter in C. verify.py has to find every
 * sample right. It was written from the description alone. */
#include <assert.h>
#include <stdio.h>
#include "pie_kernels.h"
#include "workload.h"

#define FRAMES 300u /* more than verify.py takes at once */

int main(int argc, char **argv)
{
    static bench_frame_t f;
    static i16 x[BENCH_PAST + BENCH_N] __attribute__((aligned(16)));
    FILE *out = argc == 2 ? fopen(argv[1], "wb") : NULL;
    assert(out);
    bench_crc_init();
    for (u32 k = 0u; k <= FRAMES; ++k) {
        if (k < FRAMES) {
            bench_input_with_past(x, k);
            ebm_c99_fir_q15(x + BENCH_PAST - 63u, bench_taps, f.data, BENCH_N, 64u);
        } else {
            bench_text_t t = bench_report(&f, "FIR64 host ");
            bench_say(&t, "test", "C");
            bench_tell(&t, "frames", FRAMES);
        }
        bench_seal(&f, k, k < FRAMES ? BENCH_SAMPLES : BENCH_REPORT, 0u);
        assert(fwrite(&f, BENCH_BYTES, 1u, out) == 1u);
    }
    assert(!fclose(out));
    return 0;
}
