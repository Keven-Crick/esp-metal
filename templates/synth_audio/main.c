/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* A synthesizer with four voices. On the keyboard of the PC, a to k are the white keys of a piano, and w, e, t, y and u the black
 * ones. z and x change the octave, and 1 to 4 the sound. Until you press a key, it plays by itself.
 *
 * ESP32-S3 and ESP32-C3: connect an I2S amplifier such as the MAX98357A, BCLK to GPIO4, LRC to GPIO5 and DIN to GPIO6.
 * Classic ESP32: connect GPIO25 and GND to the input of an amplifier. The pin is too weak for a speaker. */
#include "ebm_audio.h"

#define RATE  16000u /* samples per second */
#define BLOCK 128u   /* samples that are computed at once: 8 ms */
#define HOLD  44u    /* blocks that a note lasts. The PC does not tell when you let go of a key */

/* Your sounds. Per sample, the loudness rises by attack to 32767, falls by decay to sustain, and at the end by release to 0. */
static const struct { u8 wave, duty; u16 attack, decay, sustain, release; } sounds[4] = {
    { EBM_WAVE_TRIANGLE, 128u, 800u, 4u, 9000u, 3u },
    { EBM_WAVE_SQUARE, 32u, 2000u, 6u, 6000u, 4u },
    { EBM_WAVE_SINE, 128u, 20u, 1u, 24000u, 2u },
    { EBM_WAVE_NOISE, 128u, 8000u, 12u, 0u, 12u },
};

/* What it plays by itself, and the notes 108 to 119 in Hz: an octave lower is half of it. Notes have the numbers that MIDI gives
 * them, so 60 is the C in the middle of a piano. */
static const u8 tune[32] = { 62, 66, 69, 74, 61, 64, 69, 73, 59, 62, 66, 71, 57, 61, 66, 69,
                             55, 59, 62, 67, 54, 57, 62, 66, 55, 59, 62, 67, 57, 61, 64, 69 };
static const u16 highest[12] = { 4186, 4435, 4699, 4978, 5274, 5588, 5920, 6272, 6645, 7040, 7459, 7902 };

static ebm_synth_t synth;
static u32 sound, octave = 5u, next;
static struct { u32 note, left; } voices[EBM_AUDIO_VOICES]; /* what each one plays, and for how many blocks */

static void play(u32 note)
{
    u32 v = 0u;
    while (v < EBM_AUDIO_VOICES && !(voices[v].left && voices[v].note == note)) v++; /* the same key again */
    if (v == EBM_AUDIO_VOICES) v = next++ % EBM_AUDIO_VOICES;
    ebm_synth_note_on(&synth, v, (ebm_wave_t)sounds[sound].wave, highest[note % 12u], 24000u, sounds[sound].attack,
                      sounds[sound].decay, sounds[sound].sustain, sounds[sound].release, sounds[sound].duty);
    synth.voices[v].phase_inc >>= 9u - note / 12u;
    voices[v].note = note;
    voices[v].left = HOLD;
}

static void press(u8 key)
{
    static const char piano[] = "awsedftgyhujk";
    for (u32 i = 0u; piano[i]; i++) if (key == piano[i]) play(12u * octave + i);
    octave += (key == 'x' && octave < 7u) - (key == 'z' && octave > 2u);
    if (key >= '1' && key <= '4') sound = key - '1';
}

/* The way out of the chip. send() computes the next block if there is room for it, and returns 0 if not. */
#if defined(LX6)
static ebm_spsc_u8_t ring;
static u8 waiting[4u * BLOCK];
static int start(void)
{
    return ebm_spsc_u8_init(&ring, waiting, sizeof waiting) && ebm_dac_lx6_init(1u) && ebm_dac_lx6_irq_start(RATE, &ring);
}
static int send(void)
{
    i16 block[BLOCK];
    if (ebm_spsc_u8_free(&ring) < BLOCK) return 0;
    ebm_synth_render_i16(&synth, block, BLOCK);
    for (u32 i = 0u; i < BLOCK; i++) ebm_spsc_u8_push(&ring, ebm_audio_i16_to_dac_u8(block[i]));
    return 1;
}
#else
static const ebm_i2s_cfg_t amplifier = { .sample_rate_hz = RATE, .pin_bck = 4u, .pin_ws = 5u, .pin_dout = 6u, .pin_mclk = -1 };
static ebm_i2s_ring_t ring;
static i16 waiting[EBM_I2S_BLOCKS][2u * BLOCK];
static int start(void) { return ebm_i2s_tx_init(&amplifier) && ebm_i2s_ring_start(&ring, waiting[0], sizeof waiting[0]); }
static int send(void)
{
    i16 *block = ebm_i2s_ring_next(&ring);
    if (block) ebm_synth_render_stereo(&synth, block, BLOCK);
    return block != NULL;
}
#endif

int main(void)
{
    ebm_synth_init(&synth, RATE);
    if (!start()) { text("No sound: check RATE, BLOCK and the pins\n"); while (!can_print()) {} halt(); }
    for (u32 block = 0u, alone = 1u, busy = 0u;;) {
        for (u8 key; try_get(&key); alone = 0u) press(key);
        const u32 begin = cycles();
        if (!send()) continue;
        busy += cycles() - begin;
        for (u32 v = 0u; v < EBM_AUDIO_VOICES; v++) if (voices[v].left && --voices[v].left == 0u) ebm_synth_note_off(&synth, v);
        if (alone && block % 16u == 0u) play(tune[block / 16u % 32u]);
        const int ready = can_print(); /* never waits, so it also plays without a PC. The first calls send the start-up text */
        if (++block % (RATE / BLOCK)) continue;
        if (ready) { /* once per second */
            text("The sound takes "); number(busy / (CPU_MHZ * 10000u)); text(" % of the CPU"); newline();
        }
        busy = 0u;
    }
}
