/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Fixed-point 4-voice polyphonic audio synthesizer (zero float, zero libgcc). */
#include "ebm_audio.h"

/* Exact 256-entry Q15 sine lookup table: round(32767 * sin(2*pi*i/256)). */
static const i16 k_sine_lut[256] = {
         0,    804,   1608,   2410,   3212,   4011,   4808,   5602,
      6393,   7179,   7962,   8739,   9512,  10278,  11039,  11793,
     12539,  13279,  14010,  14732,  15446,  16151,  16846,  17530,
     18204,  18868,  19519,  20159,  20787,  21403,  22005,  22594,
     23170,  23731,  24279,  24811,  25329,  25832,  26319,  26790,
     27245,  27683,  28105,  28510,  28898,  29268,  29621,  29956,
     30273,  30571,  30852,  31113,  31356,  31580,  31785,  31971,
     32137,  32285,  32412,  32521,  32609,  32678,  32728,  32757,
     32767,  32757,  32728,  32678,  32609,  32521,  32412,  32285,
     32137,  31971,  31785,  31580,  31356,  31113,  30852,  30571,
     30273,  29956,  29621,  29268,  28898,  28510,  28105,  27683,
     27245,  26790,  26319,  25832,  25329,  24811,  24279,  23731,
     23170,  22594,  22005,  21403,  20787,  20159,  19519,  18868,
     18204,  17530,  16846,  16151,  15446,  14732,  14010,  13279,
     12539,  11793,  11039,  10278,   9512,   8739,   7962,   7179,
      6393,   5602,   4808,   4011,   3212,   2410,   1608,    804,
         0,   -804,  -1608,  -2410,  -3212,  -4011,  -4808,  -5602,
     -6393,  -7179,  -7962,  -8739,  -9512, -10278, -11039, -11793,
    -12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530,
    -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790,
    -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
    -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
    -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
    -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
    -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
    -30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683,
    -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
    -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
    -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
    -12539, -11793, -11039, -10278,  -9512,  -8739,  -7962,  -7179,
     -6393,  -5602,  -4808,  -4011,  -3212,  -2410,  -1608,   -804
};

u32 ebm_audio_phase_inc(u32 freq_hz, u32 sample_rate_hz)
{
    if (sample_rate_hz == 0u || freq_hz == 0u) return 0u;
    if (freq_hz >= sample_rate_hz) freq_hz %= sample_rate_hz;
    if (sample_rate_hz > 1000000u) return 0u; /* prevent (rem << 1) 32-bit overflow */

    u32 rem = freq_hz;
    u32 q = 0u;
    for (u32 bit = 0u; bit < 32u; ++bit) {
        rem <<= 1;
        q <<= 1;
        if (rem >= sample_rate_hz) {
            rem -= sample_rate_hz;
            q |= 1u;
        }
    }
    return q;
}

void ebm_synth_init(ebm_synth_t *s, u32 sample_rate_hz)
{
    if (!s) return;
    s->sample_rate_hz = (sample_rate_hz >= 4000u && sample_rate_hz <= 96000u) ? sample_rate_hz : 16000u;
    s->master_gain = 28000u;
    s->seq_step = 0u;
    for (u32 i = 0u; i < EBM_AUDIO_VOICES; ++i) {
        s->voices[i].phase = 0u;
        s->voices[i].phase_inc = 0u;
        s->voices[i].lfsr = (u16)(0xace1u ^ (i * 0x1357u));
        s->voices[i].env_level = 0u;
        s->voices[i].attack_step = 1024u;
        s->voices[i].decay_step = 256u;
        s->voices[i].sustain_level = 20000u;
        s->voices[i].release_step = 128u;
        s->voices[i].gain = 16384u;
        s->voices[i].duty = 128u;
        s->voices[i].wave = (u8)EBM_WAVE_OFF;
        s->voices[i].env_stage = (u8)EBM_ENV_OFF;
        s->voices[i].pad = 0u;
    }
}

void ebm_synth_note_on(ebm_synth_t *s, u32 voice_idx, ebm_wave_t wave, u32 freq_hz,
                       u16 gain, u16 attack_step, u16 decay_step, u16 sustain_level,
                       u16 release_step, u8 duty)
{
    if (!s || voice_idx >= EBM_AUDIO_VOICES) return;
    ebm_voice_t *v = &s->voices[voice_idx];
    v->wave = (u8)wave;
    v->phase_inc = ebm_audio_phase_inc(freq_hz, s->sample_rate_hz);
    v->gain = (gain > 32767u) ? 32767u : gain;
    v->attack_step = (attack_step == 0u) ? 32767u : attack_step;
    v->decay_step = (decay_step == 0u) ? 1u : decay_step;
    v->sustain_level = (sustain_level > 32767u) ? 32767u : sustain_level;
    v->release_step = (release_step == 0u) ? 1u : release_step;
    v->duty = (duty == 0u) ? 128u : duty;
    if (v->lfsr == 0u) v->lfsr = 0xace1u;
    v->env_stage = (u8)EBM_ENV_ATTACK;
}

void ebm_synth_note_off(ebm_synth_t *s, u32 voice_idx)
{
    if (!s || voice_idx >= EBM_AUDIO_VOICES) return;
    ebm_voice_t *v = &s->voices[voice_idx];
    if (v->env_stage != (u8)EBM_ENV_OFF) {
        v->env_stage = (u8)EBM_ENV_RELEASE;
    }
}

static u16 step_envelope(ebm_voice_t *v)
{
    u32 lvl = v->env_level;
    switch ((ebm_env_stage_t)v->env_stage) {
        case EBM_ENV_ATTACK:
            lvl += v->attack_step;
            if (lvl >= 32767u) {
                lvl = 32767u;
                v->env_stage = (u8)EBM_ENV_DECAY;
            }
            break;
        case EBM_ENV_DECAY:
            if (lvl <= v->sustain_level || lvl - v->sustain_level <= v->decay_step) {
                lvl = v->sustain_level;
                v->env_stage = (u8)EBM_ENV_SUSTAIN;
            } else {
                lvl -= v->decay_step;
            }
            break;
        case EBM_ENV_SUSTAIN:
            lvl = v->sustain_level;
            break;
        case EBM_ENV_RELEASE:
            if (lvl <= v->release_step) {
                lvl = 0u;
                v->env_stage = (u8)EBM_ENV_OFF;
            } else {
                lvl -= v->release_step;
            }
            break;
        case EBM_ENV_OFF:
        default:
            lvl = 0u;
            break;
    }
    v->env_level = (u16)lvl;
    return (u16)lvl;
}

static i16 step_osc(ebm_voice_t *v)
{
    u32 prev = v->phase;
    v->phase = prev + v->phase_inc;
    u32 top8 = prev >> 24;

    switch ((ebm_wave_t)v->wave) {
        case EBM_WAVE_SINE:
            return k_sine_lut[top8];
        case EBM_WAVE_SQUARE:
            return (top8 < (u32)v->duty) ? (i16)28000 : (i16)-28000;
        case EBM_WAVE_TRIANGLE: {
            /* 0..63 -> 0..+32767, 64..191 -> +32767..-32767, 192..255 -> -32767..0 */
            u32 p16 = prev >> 16; /* 0..65535 */
            i32 tri;
            if (p16 < 16384u) {
                tri = (i32)(p16 << 1);
            } else if (p16 < 49152u) {
                tri = 32767 - (i32)((p16 - 16384u) << 1);
            } else {
                tri = -32767 + (i32)((p16 - 49152u) << 1);
            }
            if (tri > 32767) tri = 32767;
            if (tri < -32767) tri = -32767;
            return (i16)tri;
        }
        case EBM_WAVE_NOISE: {
            /* Advance 16-bit Galois LFSR when phase wraps (or every sample if inc==0). */
            if (v->phase < prev || v->phase_inc == 0u) {
                u16 lsb = v->lfsr & 1u;
                v->lfsr >>= 1;
                if (lsb) v->lfsr ^= 0xb400u;
            }
            return (i16)((i32)v->lfsr - 32768);
        }
        case EBM_WAVE_OFF:
        default:
            return 0;
    }
}

void ebm_synth_render_i16(ebm_synth_t *s, i16 *out_pcm, u32 count)
{
    if (!s || !out_pcm || count == 0u) return;
    for (u32 n = 0u; n < count; ++n) {
        i32 mix = 0;
        for (u32 vi = 0u; vi < EBM_AUDIO_VOICES; ++vi) {
            ebm_voice_t *v = &s->voices[vi];
            if (v->wave == (u8)EBM_WAVE_OFF || v->env_stage == (u8)EBM_ENV_OFF) continue;
            u16 env = step_envelope(v);
            i16 raw = step_osc(v);
            /* Q15 * Q15 -> Q15 scaling without overflow. */
            i32 amp = ((i32)env * (i32)v->gain) >> 15;
            mix += ((i32)raw * amp) >> 17; /* divide by 4 headroom across 4 voices */
        }
        mix = (mix * (i32)s->master_gain) >> 15;
        if (mix > 32767) mix = 32767;
        if (mix < -32768) mix = -32768;
        out_pcm[n] = (i16)mix;
    }
}

void ebm_synth_demo_step(ebm_synth_t *s)
{
    if (!s) return;
    /* 16-step C-minor chiptune arpeggio + triangle bass + sine pad + noise hi-hat. */
    static const u16 lead_hz[16] = {
        523, 622, 784, 1047, 784, 622, 523, 466,
        523, 622, 784, 932,  784, 698, 622, 587
    };
    static const u16 bass_hz[4] = { 131, 156, 175, 196 };
    u32 step = s->seq_step & 15u;

    ebm_synth_note_on(s, 0u, EBM_WAVE_SQUARE, lead_hz[step],
                      24000u, 2048u, 128u, 14000u, 192u, 64u);
    if ((step & 3u) == 0u) {
        ebm_synth_note_on(s, 1u, EBM_WAVE_TRIANGLE, bass_hz[(step >> 2) & 3u],
                          28000u, 1024u, 64u, 20000u, 96u, 128u);
        ebm_synth_note_on(s, 2u, EBM_WAVE_SINE, bass_hz[(step >> 2) & 3u] * 2u,
                          16000u, 512u, 48u, 12000u, 64u, 128u);
    }
    if ((step & 1u) == 1u) {
        ebm_synth_note_on(s, 3u, EBM_WAVE_NOISE, 6000u,
                          10000u, 8192u, 512u, 0u, 512u, 128u);
    }
    s->seq_step++;
}
