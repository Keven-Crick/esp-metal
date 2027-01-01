/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Host C99 unit & negative-control test suite for ESP32-C5 freestanding math,
 * CRC-32C, SAR statistics and TSENS scaling. */
#include <stdio.h>
#include <stdlib.h>
#include "ebm_c5.h"

static int checks = 0;

static void need(int cond, const char *msg)
{
    checks++;
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        exit(1);
    }
}

int main(void)
{
    /* 1. 64-bit / 32-bit exact integer division without libgcc */
    need(ebm_udiv64_32(48000000ULL * 64ULL, 1000u) == 3072000u, "udiv64_32 basic");
    need(ebm_udiv64_32(0u, 48u) == 0u, "udiv64_32 zero");
    need(ebm_udiv64_32(12345u, 0u) == 0u, "udiv64_32 div0 safe");

    /* 2. CRC-32C standard test vector "123456789" -> 0xE3069283 */
    const u8 tv[9] = { '1','2','3','4','5','6','7','8','9' };
    u32 c = ~c5_crc32c(~0u, tv, 9u);
    need(c == 0xE3069283u, "CRC-32C RFC3720 check vector");
    u8 tv_mut[9] = { '1','2','3','4','5','6','7','8','8' };
    need(~c5_crc32c(~0u, tv_mut, 9u) != c, "CRC-32C 1-bit mutation detected");

    /* 3. SAR stats + negative control (non-power-of-2 rejected) */
    u16 samps[4] = { 100u, 102u, 104u, 106u };
    c5_sar_stats_t st;
    need(c5_sar_compute_stats(samps, 4u, 0u, &st) == 1, "sar stats valid");
    need(st.min_code == 100u && st.max_code == 106u && st.mean_q8 == (103u << 8), "sar stats mean/minmax");
    need(st.var_q8 == (5u << 8), "sar stats var=5.0");
    need(c5_sar_compute_stats(samps, 3u, 0u, &st) == 0, "sar stats rejects non-pow2");

    /* 4. TSENS conversion (raw=120 => ~32.11 C; raw=195 => ~65.00 C < 68 C ceiling) */
    i32 t120 = c5_tsens_raw_to_c_x100(120u);
    i32 t195 = c5_tsens_raw_to_c_x100(195u);
    need(t120 > 3150 && t120 < 3250, "tsens raw 120 ~32.1 C");
    need(t195 > 6450 && t195 < 6550, "tsens raw 195 ~65.0 C (< 68 C limit)");

    printf("HOST_C5_TESTS_PASS checks=%d\n", checks);
    return 0;
}
