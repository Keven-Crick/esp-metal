// SPDX-License-Identifier: MIT OR Apache-2.0
#include <stdint.h>
#include <stddef.h>

// Separate C99 translation unit, independent of the Arduino optimization level.
#define BASELINE __attribute__((noinline, noclone, optimize("O2")))

BASELINE void bench_delta_c(const int16_t *restrict x, int16_t *restrict y,
                            size_t n) {
    for (size_t i = 0; i < n; ++i)
        y[i] = (int16_t)(x[i + 1] - x[i]);
}

BASELINE uint64_t bench_energy_c(const int16_t *iq, size_t pairs) {
    uint64_t sum = 0;
    for (size_t i = 0; i < pairs; ++i) {
        int32_t re = iq[2*i], im = iq[2*i + 1];
        // Two INT16_MIN squares fit in unsigned, not signed, 32 bits.
        sum += (uint32_t)(re * re) + (uint32_t)(im * im);
    }
    return sum;
}
