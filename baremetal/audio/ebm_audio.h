/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Bare-metal fixed-point 4-voice audio synth + TRM SDM / I2S0+GDMA / LX6 DAC+TG0 IRQ drivers. */
#ifndef EBM_AUDIO_H
#define EBM_AUDIO_H

#include "ebm_types.h"
#include "ebm_spsc.h"
#include "spi_display.h" /* for ebm_gdma_tx_desc_t */

#define EBM_AUDIO_VOICES 4u

typedef enum {
    EBM_WAVE_OFF      = 0,
    EBM_WAVE_SINE     = 1,
    EBM_WAVE_SQUARE   = 2,
    EBM_WAVE_TRIANGLE = 3,
    EBM_WAVE_NOISE    = 4
} ebm_wave_t;

typedef enum {
    EBM_ENV_OFF     = 0,
    EBM_ENV_ATTACK  = 1,
    EBM_ENV_DECAY   = 2,
    EBM_ENV_SUSTAIN = 3,
    EBM_ENV_RELEASE = 4
} ebm_env_stage_t;

typedef struct {
    u32 phase;
    u32 phase_inc;
    u16 lfsr;
    u16 env_level;     /* Q15: 0..32767 */
    u16 attack_step;   /* Q15 increment per sample */
    u16 decay_step;    /* Q15 decrement per sample */
    u16 sustain_level; /* Q15 target: 0..32767 */
    u16 release_step;  /* Q15 decrement per sample */
    u16 gain;          /* Q15 voice mix gain: 0..32767 */
    u8 duty;           /* square pulse width 1..254 (128 = 50%) */
    u8 wave;           /* ebm_wave_t */
    u8 env_stage;      /* ebm_env_stage_t */
    u8 pad;
} ebm_voice_t;

typedef struct {
    u32 sample_rate_hz;
    u16 master_gain;   /* Q15: 0..32767 */
    u16 seq_step;
    ebm_voice_t voices[EBM_AUDIO_VOICES];
} ebm_synth_t;

u32 ebm_audio_phase_inc(u32 freq_hz, u32 sample_rate_hz);
void ebm_synth_init(ebm_synth_t *s, u32 sample_rate_hz);
void ebm_synth_note_on(ebm_synth_t *s, u32 voice_idx, ebm_wave_t wave, u32 freq_hz,
                       u16 gain, u16 attack_step, u16 decay_step, u16 sustain_level,
                       u16 release_step, u8 duty);
void ebm_synth_note_off(ebm_synth_t *s, u32 voice_idx);
void ebm_synth_render_i16(ebm_synth_t *s, i16 *out_pcm, u32 count);
void ebm_synth_demo_step(ebm_synth_t *s);

/* count samples, each of them twice: the same sound left and right, as I2S wants it. */
static inline void ebm_synth_render_stereo(ebm_synth_t *s, i16 *frames, u32 count)
{
    ebm_synth_render_i16(s, frames, count);
    while (count-- > 0u) frames[2u * count] = frames[2u * count + 1u] = frames[count]; /* backwards, so that none is lost */
}

static inline u8 ebm_audio_i16_to_dac_u8(i16 sample)
{
    return (u8)(((i32)sample >> 8) + 128);
}

static inline i8 ebm_audio_i16_to_sdm_i8(i16 sample)
{
    return (i8)((i32)sample >> 8);
}

/* ---- Hardware Output Drivers (TRM register-direct) ---- */

int ebm_sdm_init(u32 gpio_pin, u32 channel, u8 prescale);
void ebm_sdm_write_i8(u32 channel, i8 duty);
void ebm_sdm_stop(u32 channel);

typedef struct {
    u32 sample_rate_hz;
    u32 pin_bck;
    u32 pin_ws;
    u32 pin_dout;
    i32 pin_mclk;
} ebm_i2s_cfg_t;

typedef struct {
    u32 clkm_div_num;
    u32 bck_div_num;
    u32 actual_hz;
} ebm_i2s_clk_plan_t;

int ebm_i2s_calc_clkm(u32 src_hz, u32 sample_rate_hz, ebm_i2s_clk_plan_t *out);
int ebm_i2s_tx_init(const ebm_i2s_cfg_t *cfg);
int ebm_i2s_tx_submit_dma(const i16 *stereo_frames, u32 byte_len,
                          ebm_gdma_tx_desc_t *descs, u32 max_descs, int loop_ring);
int ebm_i2s_tx_wait_eof(u32 timeout_us, u32 *out_dma_raw);
void ebm_i2s_tx_stop(void);

/* Endless sound over I2S: DMA plays EBM_I2S_BLOCKS blocks in a circle, and the program fills each one again once it has been
 * played. ebm_i2s_tx_init comes first, and ebm_i2s_tx_stop ends it. ESP32-S3 and ESP32-C3. */
#define EBM_I2S_BLOCKS 4u

typedef struct {
    ebm_gdma_tx_desc_t desc[EBM_I2S_BLOCKS];
    i16 *frames;
    u32 block_bytes;
    u32 last; /* number of the block that was handed out last */
} ebm_i2s_ring_t;

/* stereo_frames holds all blocks, one after the other, in internal RAM. What is in them is played first, so leave them silent.
 * block_bytes is 4 to 4092, in steps of 4: one frame is a left and a right sample. Returns 0 if it is not. */
int ebm_i2s_ring_start(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes);

/* The next block to fill, or NULL if all of them are still waiting to be played. Does not wait itself. If the program comes
 * back later than after EBM_I2S_BLOCKS - 1 blocks, old sound is heard again. */
i16 *ebm_i2s_ring_next(ebm_i2s_ring_t *r);

/* Host-verifiable halves of these two, without the hardware. played is the address of the descriptor that was finished last. */
int ebm_i2s_ring_link(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes);
i16 *ebm_i2s_ring_take(ebm_i2s_ring_t *r, u32 played);

/* Classic ESP32 (LX6) Built-in 8-bit DAC (GPIO25=DAC1, GPIO26=DAC2) + TG0/T0 sample-rate IRQ. */
int ebm_dac_lx6_init(u32 channel_mask); /* bit0=DAC1(GPIO25), bit1=DAC2(GPIO26) */
void ebm_dac_lx6_write(u32 channel, u8 val);
void ebm_dac_lx6_trace_arm(u8 *buf, u32 cap);
u32 ebm_dac_lx6_trace_len(void);
int ebm_dac_lx6_irq_start(u32 sample_rate_hz, ebm_spsc_u8_t *ring);
void ebm_dac_lx6_irq_stop(void);
u32 ebm_dac_lx6_isr_samples(void);
u32 ebm_dac_lx6_isr_underruns(void);

#endif
