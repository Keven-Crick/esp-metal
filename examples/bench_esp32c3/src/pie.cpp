// SPDX-License-Identifier: MIT OR Apache-2.0
extern void telemetry(const char*,...);
#include <Arduino.h>
#include <string.h>
#include "esp_cpu.h"

extern bool cool();
extern "C" void bench_delta_c(const int16_t *, int16_t *, size_t);
extern "C" uint64_t bench_energy_c(const int16_t *, size_t);

namespace {
constexpr unsigned N = 1024, PAIRS = N / 2;
static_assert(N % 256 == 0);
alignas(16) static int16_t input[N + 8], reference[N], result[N];


inline uint32_t ticks(){return esp_cpu_get_cycle_count();}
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

void report(const char *name,unsigned n,Timing v,bool exact,bool caught){
 telemetry("{\"kernel\":\"%s\",\"n\":%u,\"cycles\":%u,\"exact\":%d,\"caught\":%d}\n",name,n,unsigned(v.cycles),exact,caught);
}
void delta128(const int16_t*x,int16_t*y){bench_delta_c(x,y,N);}
uint64_t energy128(const int16_t*x){return bench_energy_c(x,PAIRS);}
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
    Timing dv; for(unsigned j=0;j<N;++j) reference[j]=int(input[j+1])-input[j];
    bool exact = true;
    for (unsigned i = 0; i <= 9; ++i) {
        if (!dv.measure(i, [] { delta128(input, result); })) return;
        exact &= memcmp(reference, result, sizeof result) == 0;
    }
    input[8] ^= 1;
    if (!cool()) return;
    delta128(input, result);
    report("delta12", N, dv, exact, memcmp(reference, result, sizeof result) != 0);

    for (auto &x : input) x = nextWord() - 32768;
    input[0] = input[1] = INT16_MIN;
    Timing iv;
    uint64_t expected = 0, actual = 0; for(unsigned j=0;j<N;++j) expected+=int64_t(input[j])*input[j];
    exact = true;
    for (unsigned i = 0; i <= 9; ++i) {
        if (!iv.measure(i, [&] { actual = energy128(input); })) return;
        exact &= expected == actual;
    }
    input[0] ^= 1;
    if (!cool()) return;
    actual = energy128(input);
    report("iq16_energy_per_pair", PAIRS, iv, exact, expected != actual);
}