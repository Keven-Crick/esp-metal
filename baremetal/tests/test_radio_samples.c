/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. bench/firmware/radio_samples_main.c from start to end on a simulated ESP32-S3 or ESP32-C6 (radio_sim.h). What it sends goes into the file that is given, and
 * bench/radio_samples.py --check has to find everything in order there. */
#include "radio_sim.h"

static FILE *to_pc;
static char last[512];
static u32 length;
static void usb_byte(u8 b) { fputc(b, to_pc); }
void put(u8 b) { fputc(b, to_pc); if (length < sizeof last - 1u) { last[length++] = (char)b; last[length] = 0; } }
void text(const char *s) { while (*s) put((u8)*s++); }
void number(u32 x) { char s[12]; sprintf(s, "%u", x); text(s); }
void newline(void) { if (!strstr(last, "VERDICT")) length = 0u; put('\n'); }
void line(const char *key, u32 x) { char s[12]; text(key); sprintf(s, "=%08x", x); text(s); newline(); }
void flush(void) {}
void send_log(void) {}

#define main samples
#define STREAM_MS  300u
#define LISTEN_MS  10u
#define SWEEP_STEP 200u
#define OUTSIDE_BYTES 524288u
#include "../../bench/firmware/radio_samples_main.c"
#undef main

#if defined(S3)
int ebm_opi_map_80mhz(u32 *v) { (void)v; return 1; }
#else
int ebm_opi_map_80mhz(u32 *v) { (void)v; return 0; }
#endif
int ebm_opi_safe_handoff(u32 *a, u32 *b) { (void)a; (void)b; return 1; }

int main(int argc, char **argv)
{
    CHECK(argc == 2 && (to_pc = fopen(argv[1], "wb")));
    sim_reset();
    sim.noise = 7.0; /* as on an ESP32-S3: 90 steps of the converter at gain 66 */
    sim.line = 1.4;
    CHECK(samples() == 0 && !fclose(to_pc));
    printf("%s", strstr(last, "VERDICT"));
    CHECK(strstr(last, "VERDICT tx_off=1 ") && strstr(last, radio_synth.unit_hz == 30000000u ? " tx_failures=0 bursts=1 streams=1 psram=1 hot=0 " : " tx_failures=0 bursts=1 streams=1 psram=0 hot=0 ") && strstr(last, "DONE="));
    CHECK(!sim.wrong_writes && !sim.sending && !sim.on_air && !(RG(S_POWER) & (S_RECEIVE | S_TRIMS)));
    return 0;
}
