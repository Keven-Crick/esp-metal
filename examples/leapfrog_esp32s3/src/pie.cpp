// SPDX-License-Identifier: MIT
#include <Arduino.h>
#include <string.h>
#include <soc/soc_caps.h>

extern bool cool();
extern "C" void bench_delta_c(const int16_t *, int16_t *, size_t);
extern "C" uint64_t bench_energy_c(const int16_t *, size_t);

static_assert(SOC_SIMD_INSTRUCTION_SUPPORTED && SOC_SIMD_PREFERRED_DATA_ALIGNMENT == 16);
constexpr unsigned N = 1024, PAIRS = N / 2;
static_assert(N % 256 == 0);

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

#include "ebm_codec.h"
static void pred(const int16_t*x,size_t b,size_t m,unsigned,uint32_t*u){
 for(unsigned i=0;i<m;i++){int d=x[b+i];u[i]=d<0?-2*d-1:2*d;}
}
size_t fused(const int16_t*x,uint8_t*p,size_t cap){
 alignas(16) static int16_t deltas[N];
 delta128(x,deltas);return ebm_rice(deltas,N,1,p,cap,pred);
}
