/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Two cores at full speed on the classic ESP32, in plain C. The same job runs on one core, then on both
 * cores from one SRAM bank, then on both with the second core's copy in SRAM0. */
#include "cpu1_rt.h"
#include "split_bank.h"

#define ITEMS 20000u

/* An ordinary function: the sum of the CRC-32 of every number in a range. */
static u32 work(u32 first, u32 last)
{
    u32 sum = 0u;
    for (u32 n = first; n < last; ++n) {
        u32 crc = ~n;
        for (u32 bit = 0u; bit < 32u; ++bit) crc = (crc >> 1) ^ (crc & 1u ? 0xedb88320u : 0u);
        sum += ~crc;
    }
    return sum;
}

/* The same function again, in SRAM0. This one line is all it takes. */
EBM_SRAM0 static u32 work_core1(u32 first, u32 last) { return work(first, last); }

static u32 (*volatile core1_job)(u32 first, u32 last);
static volatile u32 go, done, core1_sum;

static void core1(void)
{
    while (!go) {}
    core1_sum = core1_job(ITEMS / 2u, ITEMS);
    done = 1u;
}

static u32 expected;

static void two_cores(const char *label, u32 (*job)(u32 first, u32 last))
{
    core1_job = job;
    go = done = 0u;
    if (!ebm_cpu1_start(core1)) { text("core 1 did not start"); newline(); return; }
    u32 t = cycles();
    go = 1u;
    u32 sum = work(0u, ITEMS / 2u);
    while (!done) {}
    t = cycles() - t;
    ebm_cpu1_stop();
    text(label);
    number(t / CPU_MHZ);
    text(sum + core1_sum == expected ? " us, same result" : " us, WRONG RESULT");
    newline();
}

int main(void)
{
    delay_us(30000u); /* let the loader finish its reply */
    send_log();
    line("work", (u32)(uptr)work);
    line("work_core1", (u32)(uptr)work_core1); /* 0x4008.... is SRAM0 */

    u32 t = cycles();
    expected = work(0u, ITEMS);
    t = cycles() - t;
    text("one core                 ");
    number(t / CPU_MHZ);
    text(" us");
    newline();
    two_cores("two cores, one bank      ", work);
    two_cores("two cores, a bank each   ", work_core1);
    text("DONE");
    newline();
    halt();
}
