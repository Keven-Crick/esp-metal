// SPDX-License-Identifier: MIT
#include <Arduino.h>
#include <string.h>
#include <soc/soc_caps.h>

extern bool cool();
extern "C" void bench_delta_c(const int16_t *, int16_t *, size_t);
extern "C" uint64_t bench_energy_c(const int16_t *, size_t);

namespace {
static_assert(SOC_SIMD_INSTRUCTION_SUPPORTED && SOC_SIMD_PREFERRED_DATA_ALIGNMENT == 16);
constexpr unsigned N = 1024, PAIRS = N / 2;
static_assert(N % 256 == 0);
alignas(16) static int16_t input[N + 8], reference[N], result[N];

// Aligned blocks only. Form x[i+1] in registers from successive aligned
// loads, including the last lookahead vector (one sample + seven pad lanes).
// 12-bit inputs guarantee that signed saturating subtract is exact.
__attribute__((noinline)) void delta128(const int16_t *x, int16_t *y) {
    unsigned count = N / 16;
    asm volatile(
        "wur.sar_byte %3\n\t"
        "ee.vld.128.ip q0, %0, 16\n\t"
        "1: ee.vld.128.ip q1, %0, 16\n\t"
        "ee.src.q q2, q0, q1\n\t"
        "ee.vsubs.s16 q3, q2, q0\n\t"
        "ee.vst.128.ip q3, %1, 16\n\t"
        "ee.vld.128.ip q0, %0, 16\n\t"
        "ee.src.q q2, q1, q0\n\t"
        "ee.vsubs.s16 q3, q2, q1\n\t"
        "ee.vst.128.ip q3, %1, 16\n\t"
        "addi %2, %2, -1\n\t"
        "bnez %2, 1b"
        : "+&a"(x), "+&a"(y), "+&a"(count) : "a"(2) : "memory");
}

// Signed ACCX is 40 bits. Even at both negative rails each 128-pair
// subtotal is at most 2^38. Widen before combining subtotals.
__attribute__((noinline)) uint64_t energy128(const int16_t *x) {
    uint64_t sum = 0;
    for (unsigned block = 0; block < PAIRS / 128; ++block) {
        uint32_t lo, hi;
        unsigned count = 16;
        asm volatile(
            "ee.zero.accx\n\t"
            "1: ee.vld.128.ip q0, %0, 16\n\t"
            "ee.vld.128.ip q1, %0, 16\n\t"
            "ee.vmulas.s16.accx q0, q0\n\t"
            "ee.vmulas.s16.accx q1, q1\n\t"
            "addi %1, %1, -1\n\t"
            "bnez %1, 1b\n\t"
            "rur.accx_0 %2\n\t"
            "rur.accx_1 %3"
            : "+&a"(x), "+&a"(count), "=a"(lo), "=a"(hi) :: "memory");
        sum += (uint64_t(hi & 255) << 32) | lo;
    }
    return sum;
}

inline uint32_t ticks() {
    uint32_t t;
    asm volatile("rsr.ccount %0" : "=a"(t) :: "memory");
    return t;
}

// One warm-up followed by best of nine whole calls. No interrupt masking.
struct Timing {
    uint32_t cycles = UINT32_MAX;
    template<class F> bool measure(unsigned trial, F kernel) {
        if (!cool()) return false;
        uint32_t start = ticks();
        kernel();
        uint32_t elapsed = ticks() - start;
        if (trial && elapsed < cycles) cycles = elapsed;
        return true;
    }
};

void report(const char *name, unsigned n, Timing c, Timing v, bool exact, bool caught) {
    const double a = double(c.cycles) / n, b = double(v.cycles) / n;
    Serial.printf("{\"test\":\"pie\",\"kernel\":\"%s\",\"samples\":%u,\"MHz\":240,"
                  "\"stat\":\"min9\",\"c99_O2_cycles\":%u,\"pie_cycles\":%u,"
                  "\"c_cycles_per_sample\":%.4f,\"pie_cycles_per_sample\":%.4f,"
                  "\"c_MSps\":%.4f,\"pie_MSps\":%.4f,\"speedup\":%.4f,"
                  "\"bit_exact\":%s,\"flip_caught\":%s,\"ok\":%s}\n",
                  name, n, unsigned(c.cycles), unsigned(v.cycles), a, b,
                  240/a, 240/b, a/b, exact ? "true" : "false",
                  caught ? "true" : "false", exact && caught ? "true" : "false");
}
} // namespace

void pie() {
    uint32_t state = 0x2232;
    auto nextWord = [&]() {
        state = state * 1664525u + 1013904223u;
        return int(state >> 16);
    };
    for (auto &x : input) x = nextWord() & 4095;
    input[7] = input[9] = 0;
    input[8] = 4095;
    Timing dc, dv;
    bool exact = true;
    for (unsigned i = 0; i <= 9; ++i) {
        if (!dc.measure(i, [] { bench_delta_c(input, reference, N); })) return;
        if (!dv.measure(i, [] { delta128(input, result); })) return;
        exact &= memcmp(reference, result, sizeof result) == 0;
    }
    input[8] ^= 1;
    if (!cool()) return;
    delta128(input, result);
    report("delta12", N, dc, dv, exact, memcmp(reference, result, sizeof result) != 0);

    for (auto &x : input) x = nextWord() - 32768;
    input[0] = input[1] = INT16_MIN;
    Timing ic, iv;
    uint64_t expected = 0, actual = 0;
    exact = true;
    for (unsigned i = 0; i <= 9; ++i) {
        if (!ic.measure(i, [&] { expected = bench_energy_c(input, PAIRS); })) return;
        if (!iv.measure(i, [&] { actual = energy128(input); })) return;
        exact &= expected == actual;
    }
    input[0] ^= 1;
    if (!cool()) return;
    actual = energy128(input);
    report("iq16_energy_per_pair", PAIRS, ic, iv, exact, expected != actual);
}
