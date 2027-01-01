/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Checks the jobs of apps/split_bank_jobs.h against independent references, that two halves add up to
 * the whole, and that the whole gives the sum the board has to reproduce from either code bank. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../apps/split_bank_jobs.h"
#include "smp_ipc.h"

static void whole_and_halves(const char *name, u32 (*job)(u32, u32), u32 items, u32 sum)
{
    u32 whole = job(0u, items), low = job(0u, items / 2u), high = job(items / 2u, items);
    printf("split_bank: %s 0x%08x\n", name, whole);
    fflush(stdout); /* keep the value if the next line fails */
    assert(low + high == whole);
    assert(whole == sum);
}

int main(void)
{
    jobs_init();

    for (u32 b = 0u; b < CHECKSUM_ITEMS; ++b) assert(checksum_job(b, b + 1u) == ebm_smp_compute_block(b));

    u32 h[8] = { 0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    const u32 abc[16] = { 0x80636261u, [15] = 0x18000000u }; /* FIPS 180-4 example, "abc" */
    const u32 want[8] = { 0xba7816bfu, 0x8f01cfeau, 0x414140deu, 0x5dae2223u, 0xb00361a3u, 0x96177a9cu, 0xb410ff61u, 0xf20015adu };
    sha256_block(h, abc);
    assert(memcmp(h, want, sizeof h) == 0);

    u32 thousandths = 0u;
    for (u32 r = 0u; r < PARSE_ITEMS; ++r) {
        double v[3];
        assert(sscanf((const char *)parse_in[r], "%lf,%lf,%lf", &v[0], &v[1], &v[2]) == 3);
        for (u32 n = 0u; n < 3u; ++n) thousandths += (u32)(i32)(v[n] * 1000.0 + (v[n] < 0 ? -0.5 : 0.5));
    }
    assert(parse_job(0u, PARSE_ITEMS) == 256u * thousandths);

    for (u32 fast = 0u; fast < 2u; ++fast) { /* a low-pass keeps a constant and removes the fastest swing */
        for (u32 i = 0u; i < 1024u + 31u; ++i) filter_in[i] = fast && (i & 1u) ? -16384 : 16384;
        filter_job(0u, FILTER_ITEMS);
        for (u32 i = 0u; i < 1024u; ++i) assert(filter_out[i] == (fast ? 0 : 16001)); /* 16384 * 32002 / 32768 */
    }
    jobs_init();

    copy_job(0u, COPY_ITEMS);
    assert(memcmp(pixels.frame[0], pixels.frame[1], sizeof pixels.frame[0]) == 0);
    assert(copy_job(0u, 32u) + copy_apart_job(32u, 64u) == copy_job(0u, 64u));

    whole_and_halves("checksum", checksum_job, CHECKSUM_ITEMS, CHECKSUM_SUM);
    whole_and_halves("hash", hash_job, HASH_ITEMS, HASH_SUM);
    whole_and_halves("filter", filter_job, FILTER_ITEMS, FILTER_SUM);
    whole_and_halves("parser", parse_job, PARSE_ITEMS, PARSE_SUM);
    whole_and_halves("copy", copy_job, COPY_ITEMS, COPY_SUM);
    whole_and_halves("straight", straight_job, STRAIGHT_ITEMS, STRAIGHT_SUM);
    puts("split_bank: ALL CHECKS PASSED");
    return 0;
}
