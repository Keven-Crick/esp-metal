/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Does the ESP32-C5 deliver what baremetal/radio/ebm_radio.h promises? Receive-only, and only from RAM. It uses nothing but that interface.
 *
 * It starts with G, takes about 20 s and ends with VERDICT and DONE. For each of the three formats at 2784 MHz, and for 8 bits also at 5280 MHz:
 *   STREAM   two blocks of 96 KiB right after each other, sent to the PC as EBM1 frames. In the second one, service() takes as long as the driver allows. A harmonic of the
 *            board's 48 MHz crystal is in them. Its phase shows every sample that is missing or was taken at the wrong time, and from one block to the next whether the
 *            hole between them is as long as the driver says. bench/radio_samples.py checks that
 *   LONG     8 blocks of 192 KiB, also with a slow service(). Each has to be whole
 *   TAKE     0.4 s with 1 bit on four mobile network frequencies. bench/lte_mib.py looks for what each cell tells everybody about itself
 * spare= is the number of CPU cycles that were left at the tightest moment.
 *
 * Build: make -C baremetal CHIP=c5 APP=rf_rx TARGET=ram MAIN=../bench/firmware/radio_c5_main.c OUT=/tmp/radio_c5 EXTRA_INC="-Ic5 -Idrivers -Iradio" \
 *          EXTRA_SRC="drivers/crc32c.c radio/c5_radio_backend.c" */
#include "radio_bench.h"

#define STORE    ((u8 *)0x40830000u) /* 192 KiB behind this program. Only the boot ROM used them, and nothing calls that any more */
#define SIZE     196608u

static ebm_radio_t r;
static u32 box[FRAME / 4u]; /* one frame */
static u32 good = 1u;

static void data(const char *name, const ebm_radio_block_t *b, u32 khz, const u8 *from, u32 bytes)
{
    text("DATA "); text(name); say("rate", b->rate_hz); say("bits", b->bits); say("bytes", bytes); say("khz", khz); say_i("if_hz", b->if_hz); say("mirrored", 0u); say("gain", r.gain);
    say("clipped", b->clipped); say("antenna", 0u); say("first", (u32)b->first); say("lost", (u32)b->lost); say("crystal_mhz", 48u); say("tick_mhz", CPU_MHZ);
    newline();
    flush();
    for (u32 at = 0u, frame = 0u; at < bytes; ++frame) {
        const u32 n = bytes - at < PAYLOAD ? bytes - at : PAYLOAD;
        for (u32 k = 0u; k < n; k += 4u) box[7u + k / 4u] = ((const u32 *)(const void *)(from + at))[k / 4u];
        head(box, frame, b->bits, n);
        write_all((const u8 *)box, 28u + n);
        at += n;
    }
    newline();
}

/* As slow as the driver allows. About 8 cycles are for the way in and out. */
static void slow(void *context)
{
    u32 t, now;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t));
    const u32 enough = *(const u32 *)context - 8u;
    do __asm__ volatile("csrr %0, mcycle" : "=r"(now)); while (now - t < enough);
}

static int tune(u32 khz, u32 rate_hz, u32 bits)
{
    ebm_radio_tune_info_t at;
    r.service = 0;
    int result = ebm_radio_tune(&r, (u64)khz * 1000u, &at);
    text("TUNE"); say("khz", khz); say_i("result", result); say_i("if_hz", at.if_hz); say_i("dc_i_x16", at.dc_i_x16); say_i("dc_q_x16", at.dc_q_x16); say_i("temp_c_x100", at.temp_c_x100);
    newline();
    if (result == EBM_RADIO_OK) result = ebm_radio_stream_start(&r, rate_hz, bits);
    if (result != EBM_RADIO_OK) good = 0u;
    return result == EBM_RADIO_OK;
}

static void look_at(u32 khz, u32 rate_hz, u32 bits)
{
    ebm_radio_block_t b[2];
    int result[2];
    i32 spare[2];
    u32 whole = 0u, clipped = 0u;
    if (!tune(khz, rate_hz, bits)) return;
    for (u32 k = 0u; k < 2u; ++k) {
        result[k] = ebm_radio_stream_read(&r, STORE + k * (SIZE / 2u), SIZE / 2u, 0u, &b[k]);
        spare[k] = r.spare_cycles;
        r.service = slow;
    }
    for (u32 k = 0u; k < 2u; ++k) {
        text("STREAM"); say("rate", rate_hz); say("bits", bits); say_i("result", result[k]); say_i("spare", spare[k]); say("service_cycles", k ? r.service_cycles : 0u);
        if (result[k] > 0) { say("lost", (u32)b[k].lost); say("clipped", b[k].clipped); }
        newline();
        if (result[k] > 0) data("stream", &b[k], khz, STORE + k * (SIZE / 2u), (u32)result[k]);
        if (result[k] != (int)(SIZE / 2u)) good = 0u;
    }

    const u32 checks = r.tx_checks;
    spare[0] = 0x7FFFFFFF;
    result[0] = EBM_RADIO_OK;
    for (u32 k = 0u; k < 8u && result[0] >= 0; ++k) {
        result[0] = ebm_radio_stream_read(&r, STORE, SIZE, 0u, &b[0]);
        if (r.spare_cycles < spare[0]) spare[0] = r.spare_cycles;
        whole += result[0] == (int)SIZE;
        clipped += b[0].clipped;
    }
    text("LONG"); say("rate", rate_hz); say("bits", bits); say_i("result", result[0]); say("whole", whole); say("of", 8u); say_i("spare", spare[0]); say("service_cycles", r.service_cycles);
    say("clipped", clipped); say("tx_checks", r.tx_checks - checks); say("tx_failures", r.tx_failures);
    newline();
    if (whole != 8u) good = 0u;
    if (result[0] >= 0) (void)ebm_radio_stream_stop(&r);
}

static void take(u32 khz)
{
    ebm_radio_block_t b;
    if (!tune(khz, 1920000u, 1u)) return;
    const int result = ebm_radio_stream_read(&r, STORE, SIZE, 0u, &b);
    if (result > 0) data("take", &b, khz, STORE, (u32)result); else good = 0u;
    (void)ebm_radio_stream_stop(&r);
}

int main(void)
{
    static const u32 cells[] = { 2120000u, 2147500u, 2172500u, 2355000u };
    ebm_crc32c_init();
    command('G');
    send_log();
    text("RADIO_C5"); say("version", 3u); say("cpu_mhz", CPU_MHZ);
    newline();
    flush();
    (void)ebm_radio_close(&r); /* a restart through USB keeps what the program before had switched on */
    const int opened = ebm_radio_open(&r);
    r.context = &r.service_cycles;
    text("OPEN"); say_i("result", opened); say("tx_failures", r.tx_failures);
    newline();
    if (opened == EBM_RADIO_OK) {
        look_at(2783950u, 250000u, 8u);
        look_at(2783950u, 480000u, 4u);
        look_at(2783700u, 1920000u, 1u);
        look_at(5279950u, 250000u, 8u);
        for (u32 k = 0u; k < sizeof cells / sizeof *cells; ++k) take(cells[k]);
    } else good = 0u;
    const u32 off = (u32)ebm_radio_tx_interlock_ok(&r), checks = r.tx_checks, failures = r.tx_failures;
    (void)ebm_radio_close(&r);
    text("VERDICT"); say("tx_off", off); say("tx_checks", checks); say("tx_failures", failures); say("streams", good);
    newline();
    line("DONE", r.temp_raw);
    return 0;
}
