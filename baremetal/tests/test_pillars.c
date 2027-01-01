/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Comprehensive host verification suite for baremetal gfx, spi/qspi display, i2c, audio,
 * passive radio inspection, SPSC rings, and EBM1 telemetry (-O2 and ASan+UBSan). */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ebm_types.h"
#include "ebm_spsc.h"
#include "ebm_gfx.h"
#include "spi_display.h"
#include "qspi_display.h"
#include "i2c_master.h"
#include "i2c_devices.h"
#include "ebm_audio.h"
#include "ebm_radio_inspect.h"
#include "ebm_telemetry.h"

static u32 xorshift32(u32 *state)
{
    u32 x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static void render_deterministic_scene(ebm_fb_t *fb)
{
    static u16 tiles[4 * 16 * 16];
    static u8 map[8 * 6];
    static u16 sprite[16 * 16];
    static u16 hud[128 * 16];
    static int init_done = 0;

    if (!init_done) {
        for (u32 t = 0u; t < 4u; ++t) {
            for (u32 y = 0u; y < 16u; ++y) {
                for (u32 x = 0u; x < 16u; ++x) {
                    u8 r = (u8)((t * 50u + x * 10u) & 0xffu);
                    u8 g = (u8)((y * 14u + t * 30u) & 0xffu);
                    u8 b = (u8)(((x ^ y) * 15u) & 0xffu);
                    tiles[t * 256u + y * 16u + x] = ebm_rgb565(r, g, b);
                }
            }
        }
        for (u32 i = 0u; i < 48u; ++i) {
            map[i] = (u8)((i * 3u + 1u) & 3u);
        }
        for (u32 y = 0u; y < 16u; ++y) {
            for (u32 x = 0u; x < 16u; ++x) {
                int dx = (int)x - 8;
                int dy = (int)y - 8;
                sprite[y * 16u + x] = (dx * dx + dy * dy <= 36)
                    ? ebm_rgb565(255u, 200u, 32u)
                    : 0xf81fu;
            }
        }
        for (u32 i = 0u; i < 128u * 16u; ++i) {
            hud[i] = ebm_rgb565(16u, 64u, 96u);
        }
        init_done = 1;
    }

    ebm_gfx_fill_rect(fb, 0, 0, 128, 96, ebm_rgb565(4u, 8u, 16u));
    ebm_gfx_draw_tilemap(fb, map, 8, 6, tiles, 4u, 16, 16, 5, 3);
    ebm_gfx_fill_rect(fb, -4, 10, 12, 17, ebm_rgb565(220u, 40u, 40u));
    ebm_gfx_fill_rect(fb, 120, 88, 20, 20, ebm_rgb565(40u, 220u, 40u));
    ebm_gfx_blit_colorkey(fb, 37, 29, sprite, 16, 16, 16, 0xf81fu);
    ebm_gfx_blit_colorkey(fb, -6, 60, sprite, 16, 16, 16, 0xf81fu);
    ebm_gfx_blend50(fb, 0, 0, hud, 128, 16, 128);
    ebm_gfx_draw_text(fb, 4, 4, "EBM GFX 123!", 0xffffu, 0x0000u, 1);
    ebm_gfx_draw_text(fb, 8, 76, "STRIP=FULL", ebm_rgb565(255u, 255u, 0u), ebm_rgb565(0u, 0u, 64u), 0);
}

static void test_pillar1_gfx(const char *frame_dump_path)
{
    /* 1. Exact RGB565 blend50 scalar vs S3 PIE algebraic model + channel arithmetic. */
    static const u16 corners[9] = {
        0x0000u, 0xffffu, 0x0821u, 0xf7deu, 0x7befu, 0x8000u, 0x7fffu, 0x5555u, 0xaaaau
    };
    for (u32 ci = 0u; ci < 9u; ++ci) {
        u16 b = corners[ci];
        for (u32 a = 0u; a <= 0xffffu; ++a) {
            u16 s = ebm_gfx_blend50_pixel((u16)a, b);
            u16 p = ebm_gfx_blend50_pie_model_pixel((u16)a, b);
            assert(s == p);
            /* Verify exact per-channel integer average (c0 + c1) / 2 without bleed. */
            u32 ra = (a >> 11) & 31u, rb = (b >> 11) & 31u;
            u32 ga = (a >> 5)  & 63u, gb = (b >> 5)  & 63u;
            u32 ba =  a        & 31u, bb =  b        & 31u;
            u32 expected = (((ra + rb) >> 1) << 11) | (((ga + gb) >> 1) << 5) | ((ba + bb) >> 1);
            assert((u32)s == expected);
        }
    }
    u32 rng = 0xdeadbeefu;
    for (u32 i = 0u; i < 100000u; ++i) {
        u32 v = xorshift32(&rng);
        u16 a = (u16)(v & 0xffffu);
        u16 b = (u16)(v >> 16);
        assert(ebm_gfx_blend50_pixel(a, b) == ebm_gfx_blend50_pie_model_pixel(a, b));
    }

    /* 2. Clipping, zero-size, negative coords, unaligned widths, and stride > width. */
    u16 buf_a[40 * 30];
    u16 buf_b[40 * 30];
    u16 pat[33 * 19];
    for (u32 i = 0u; i < 40u * 30u; ++i) {
        buf_a[i] = 0x1111u;
        buf_b[i] = 0x1111u;
    }
    for (u32 i = 0u; i < 33u * 19u; ++i) {
        pat[i] = ((i % 5u) == 0u) ? 0xf81fu : (u16)(0x2000u + i * 17u);
    }

    ebm_fb_t fba, fbb;
    assert(!ebm_fb_init(&fba, NULL, 10, 10, 10));
    assert(!ebm_fb_init(&fba, buf_a, 0, 10, 10));
    assert(!ebm_fb_init(&fba, buf_a, 10, 10, 9));
    assert(ebm_fb_init(&fba, buf_a, 33, 25, 40));
    assert(ebm_fb_init(&fbb, buf_b, 33, 25, 40));

    /* Zero/negative/offscreen rects must be no-ops. */
    ebm_gfx_fill_rect(&fba, 5, 5, 0, 10, 0xaaaau);
    ebm_gfx_fill_rect(&fba, 5, 5, 10, -3, 0xaaaau);
    ebm_gfx_fill_rect(&fba, -20, 0, 20, 10, 0xaaaau);
    ebm_gfx_fill_rect(&fba, 33, 0, 10, 10, 0xaaaau);
    ebm_gfx_fill_rect(&fba, 0, 25, 10, 10, 0xaaaau);
    assert(memcmp(buf_a, buf_b, sizeof buf_a) == 0);

    /* Unaligned widths and negative clip parity between dispatched and scalar calls. */
    ebm_gfx_fill_rect(&fba, -3, -2, 19, 11, 0x3333u);
    ebm_gfx_fill_rect_scalar(&fbb, -3, -2, 19, 11, 0x3333u);
    assert(memcmp(buf_a, buf_b, sizeof buf_a) == 0);

    ebm_gfx_blit_opaque(&fba, 7, 3, pat, 31, 17, 33);
    ebm_gfx_blit_opaque_scalar(&fbb, 7, 3, pat, 31, 17, 33);
    assert(memcmp(buf_a, buf_b, sizeof buf_a) == 0);

    ebm_gfx_blit_colorkey(&fba, -5, 4, pat, 29, 19, 33, 0xf81fu);
    ebm_gfx_blit_colorkey_scalar(&fbb, -5, 4, pat, 29, 19, 33, 0xf81fu);
    assert(memcmp(buf_a, buf_b, sizeof buf_a) == 0);

    ebm_gfx_blend50(&fba, 1, -1, pat, 33, 19, 33);
    ebm_gfx_blend50_scalar(&fbb, 1, -1, pat, 33, 19, 33);
    assert(memcmp(buf_a, buf_b, sizeof buf_a) == 0);

    /* Guard columns [33..39] beyond width must remain untouched (0x1111). */
    for (u32 y = 0u; y < 25u; ++y) {
        for (u32 x = 33u; x < 40u; ++x) {
            assert(buf_a[y * 40u + x] == 0x1111u);
        }
    }

    /* 3. Full-frame vs double-buffered non-divisible strip rendering (128x96, strip_h=13). */
    u16 full_frame[128 * 96];
    u16 strip_assembled[128 * 96];
    u16 sbuf0[128 * 13];
    u16 sbuf1[128 * 13];
    ebm_fb_t full_fb;
    assert(ebm_fb_init(&full_fb, full_frame, 128, 96, 128));
    render_deterministic_scene(&full_fb);

    ebm_strip_t st;
    assert(ebm_strip_init(&st, sbuf0, sbuf1, 128, 96, 13));
    ebm_fb_t sfb;
    u32 bidx = 0u;
    u32 strips_seen = 0u;
    while (ebm_strip_next(&st, &sfb, &bidx)) {
        assert(bidx == (strips_seen & 1u));
        render_deterministic_scene(&sfb);
        memcpy(&strip_assembled[sfb.origin_y * 128], sfb.pixels, (size_t)sfb.width * (size_t)sfb.height * 2u);
        strips_seen++;
    }
    assert(strips_seen == 8u); /* ceil(96 / 13) = 8 */
    assert(memcmp(full_frame, strip_assembled, sizeof full_frame) == 0);

    u32 frame_crc = ~ebm_crc32c_update(0xffffffffu, (const u8 *)full_frame, sizeof full_frame);
    assert(frame_crc != 0u);
    printf("PILLAR1_FRAME_CRC32C=0x%08x\n", frame_crc);

    if (frame_dump_path) {
        FILE *fp = fopen(frame_dump_path, "wb");
        assert(fp != NULL);
        assert(fwrite(full_frame, 1u, sizeof full_frame, fp) == sizeof full_frame);
        fclose(fp);
    }

    /* 4. SPI clock calc, QSPI framing, panel window encoding, GDMA TX descriptor chain. */
    u32 actual = 0u;
    u32 reg80 = ebm_spi_clock_reg_calc(80000000u, 80000000u, &actual);
    assert(reg80 == EBM_BIT(31) && actual == 80000000u);
    u32 reg40 = ebm_spi_clock_reg_calc(80000000u, 40000000u, &actual);
    assert(reg40 != 0u && actual == 40000000u);
    u32 reg20 = ebm_spi_clock_reg_calc(80000000u, 20000000u, &actual);
    assert(reg20 != 0u && actual == 20000000u);
    u32 reg1 = ebm_spi_clock_reg_calc(80000000u, 1000000u, &actual);
    assert(reg1 != 0u && actual >= 950000u && actual <= 1050000u);
    assert(ebm_spi_clock_reg_calc(0u, 20000000u, &actual) == 0u);

    assert(ebm_qspi_cmd_addr(0x2cu) == 0x002c0000u);
    assert(ebm_qspi_cmd_addr(0x2au) == 0x002a0000u);

    ebm_panel_t p;
    ebm_panel_preset_amoled18(&p);
    assert(p.width == 368u && p.height == 448u && p.col_offset == 16u && p.spi.pin_cs == 12u);
    u8 caset[4], raset[4];
    ebm_panel_encode_window(&p, 0u, 32u, 367u, 63u, caset, raset);
    assert(caset[0] == 0x00u && caset[1] == 0x10u); /* 0 + 16 = 0x0010 */
    assert(caset[2] == 0x01u && caset[3] == 0x7fu); /* 367 + 16 = 383 = 0x017F */
    assert(raset[0] == 0x00u && raset[1] == 0x20u && raset[2] == 0x00u && raset[3] == 0x3fu);

    ebm_panel_preset_es3c35p(&p);
    assert(p.width == 320u && p.height == 480u && p.spi.pin_cs == 10u && p.spi.pin_d3 == 9u);

    ebm_gdma_tx_desc_t descs[8];
    assert(ebm_spi_build_tx_descs(descs, 8u, 0x3fca1000u, 0x3fca2000u, 0u) == 0u);
    assert(ebm_spi_build_tx_descs(descs, 1u, 0x3fca1000u, 0x3fca2000u, 4093u) == 0u); /* overflow */
    u32 nd = ebm_spi_build_tx_descs(descs, 8u, 0x3fca1000u, 0x3fca2000u, 23552u);
    assert(nd == 6u); /* 5 * 4092 + 3092 = 23552 */
    for (u32 i = 0u; i < nd; ++i) {
        assert((descs[i].ctrl & EBM_BIT(31)) != 0u); /* OWN */
        if (i + 1u < nd) {
            assert((descs[i].ctrl & EBM_BIT(30)) == 0u);
            assert(descs[i].next == 0x3fca1000u + (i + 1u) * 12u);
            assert((descs[i].ctrl & 0xfffu) == 4092u);
        } else {
            assert((descs[i].ctrl & EBM_BIT(30)) != 0u); /* EOF on last */
            assert(descs[i].next == 0u);
            assert((descs[i].ctrl & 0xfffu) == 3092u);
        }
    }
    printf("PILLAR1_GFX_PASS\n");
}

static void test_pillar2_i2c(void)
{
    ebm_i2c_timing_t tm;
    assert(ebm_i2c_calc_timing(40000000u, 100000u, &tm) == 1);
    assert(tm.scl_low == 200u && tm.scl_high + tm.scl_wait_high == 200u);
    assert(ebm_i2c_calc_timing(40000000u, 400000u, &tm) == 1);
    assert(tm.scl_low == 50u && tm.scl_high + tm.scl_wait_high == 50u);
    assert(ebm_i2c_calc_timing(80000000u, 100000u, &tm) == 1);
    assert(tm.scl_low == 400u);
    assert(ebm_i2c_calc_timing(80000000u, 400000u, &tm) == 1);
    assert(tm.scl_low == 100u);
    assert(ebm_i2c_calc_timing(40000000u, 0u, &tm) == 0);
    assert(ebm_i2c_calc_timing(40000000u, 1000000u, &tm) == 0);
    assert(ebm_i2c_calc_timing(40000000u, 100000u, NULL) == 0);

    /* Command opcodes: S3/C3 vs LX6. */
    assert(ebm_i2c_encode_cmd(1, EBM_I2C_OP_RSTART, 0, 0, 0, 0u) == (6u << 11));
    assert(ebm_i2c_encode_cmd(1, EBM_I2C_OP_WRITE,  0, 0, 1, 3u) == ((1u << 11) | EBM_BIT(8) | 3u));
    assert(ebm_i2c_encode_cmd(1, EBM_I2C_OP_READ,   1, 0, 0, 1u) == ((3u << 11) | EBM_BIT(10) | 1u));
    assert(ebm_i2c_encode_cmd(1, EBM_I2C_OP_STOP,   0, 0, 0, 0u) == (2u << 11));
    assert(ebm_i2c_encode_cmd(0, EBM_I2C_OP_RSTART, 0, 0, 0, 0u) == (0u << 11));
    assert(ebm_i2c_encode_cmd(0, EBM_I2C_OP_READ,   0, 0, 0, 4u) == ((2u << 11) | 4u));
    assert(ebm_i2c_encode_cmd(0, EBM_I2C_OP_STOP,   0, 0, 0, 0u) == (3u << 11));

    /* FT3168 / CST816 5-byte touch parser. */
    ebm_touch_pt_t pt;
    u8 raw_rel[5] = { 0x00u, 0x01u, 0x20u, 0x01u, 0x40u };
    assert(ebm_touch_parse_5b(raw_rel, 368u, 448u, &pt) == 1);
    assert(pt.pressed == 0u && pt.points == 0u);

    u8 raw_hit[5] = { 0x01u, 0x81u, 0x2cu, 0x41u, 0x90u }; /* x=0x12C=300, y=0x190=400 */
    assert(ebm_touch_parse_5b(raw_hit, 368u, 448u, &pt) == 1);
    assert(pt.pressed == 1u && pt.x == 300u && pt.y == 400u);

    u8 raw_oob[5] = { 0x02u, 0x0fu, 0xffu, 0x0fu, 0xffu }; /* clamps to 367, 447 */
    assert(ebm_touch_parse_5b(raw_oob, 368u, 448u, &pt) == 1);
    assert(pt.pressed == 1u && pt.x == 367u && pt.y == 447u);

    /* INA219 bus voltage parser: 3300 mV -> raw = (3300/4) << 3 = 825 << 3 = 0x19C8. */
    assert(ebm_ina219_parse_bus_mv(0x19u, 0xc8u) == 3300u);
    assert(ebm_ina219_parse_bus_mv(0x27u, 0x10u) == 5000u); /* 1250 << 3 = 0x2710 */
    printf("PILLAR2_I2C_PASS\n");
}

static void test_pillar3_audio_and_spsc(void)
{
    /* 1. Phase increment bit-exact against 64-bit reference. */
    static const u32 srs[5] = { 8000u, 16000u, 22050u, 44100u, 48000u };
    static const u32 freqs[8] = { 1u, 55u, 131u, 440u, 1000u, 2637u, 7999u, 15999u };
    for (u32 si = 0u; si < 5u; ++si) {
        for (u32 fi = 0u; fi < 8u; ++fi) {
            u32 sr = srs[si];
            u32 f = freqs[fi];
            if (f >= sr) continue;
            u32 got = ebm_audio_phase_inc(f, sr);
            u32 ref = (u32)((((u64)f) << 32) / (u64)sr);
            assert(got == ref);
        }
    }
    assert(ebm_audio_phase_inc(0u, 16000u) == 0u);
    assert(ebm_audio_phase_inc(440u, 0u) == 0u);

    /* 2. All 4 waveforms + ADSR transitions + polyphonic determinism. */
    ebm_synth_t s1, s2;
    ebm_synth_init(&s1, 16000u);
    ebm_synth_init(&s2, 16000u);
    ebm_synth_demo_step(&s1);
    ebm_synth_demo_step(&s2);

    i16 pcm1[1024], pcm2[1024];
    ebm_synth_render_i16(&s1, pcm1, 512u);
    ebm_synth_note_off(&s1, 0u);
    ebm_synth_render_i16(&s1, pcm1 + 512, 512u);

    ebm_synth_render_i16(&s2, pcm2, 512u);
    ebm_synth_note_off(&s2, 0u);
    ebm_synth_render_i16(&s2, pcm2 + 512, 512u);
    assert(memcmp(pcm1, pcm2, sizeof pcm1) == 0);

    /* Ensure output is non-trivial audio with both positive and negative excursions. */
    i16 pmin = 32767, pmax = -32768;
    for (u32 i = 0u; i < 1024u; ++i) {
        if (pcm1[i] < pmin) pmin = pcm1[i];
        if (pcm1[i] > pmax) pmax = pcm1[i];
    }
    assert(pmin < -1000 && pmax > 1000);

    /* Verify voice 0 reached OFF after release. */
    assert(s1.voices[0].env_stage == (u8)EBM_ENV_OFF);

    /* Format conversions. */
    assert(ebm_audio_i16_to_dac_u8(-32768) == 0u);
    assert(ebm_audio_i16_to_dac_u8(0) == 128u);
    assert(ebm_audio_i16_to_dac_u8(32767) == 255u);
    assert(ebm_audio_i16_to_sdm_i8(-32768) == -128);
    assert(ebm_audio_i16_to_sdm_i8(0) == 0);
    assert(ebm_audio_i16_to_sdm_i8(32767) == 127);

    /* 3. I2S clock planner. */
    ebm_i2s_clk_plan_t plan;
    assert(ebm_i2s_calc_clkm(160000000u, 16000u, &plan) == 1);
    assert(plan.bck_div_num == 8u && plan.actual_hz >= 15800u && plan.actual_hz <= 16200u);
    assert(ebm_i2s_calc_clkm(160000000u, 44100u, &plan) == 1);
    assert(plan.actual_hz >= 43000u && plan.actual_hz <= 45000u);
    assert(ebm_i2s_calc_clkm(160000000u, 48000u, &plan) == 1);
    assert(plan.actual_hz >= 47000u && plan.actual_hz <= 49000u);
    assert(ebm_i2s_calc_clkm(160000000u, 500u, &plan) == 0);

    /* 4. Lock-free SPSC rings (i16 & u8): wrap-around, full overrun, empty underrun. */
    i16 st16[16];
    ebm_spsc_i16_t r16;
    assert(!ebm_spsc_i16_init(&r16, st16, 15u)); /* non-pow2 rejected */
    assert(ebm_spsc_i16_init(&r16, st16, 16u));
    i16 outv = 0;
    assert(!ebm_spsc_i16_pop(&r16, &outv));
    assert(r16.underruns == 1u);
    for (u32 cycle = 0u; cycle < 100u; ++cycle) {
        for (i32 k = 0; k < 16; ++k) {
            assert(ebm_spsc_i16_push(&r16, (i16)(cycle * 16u + (u32)k)));
        }
        assert(!ebm_spsc_i16_push(&r16, 999)); /* full */
        for (i32 k = 0; k < 16; ++k) {
            assert(ebm_spsc_i16_pop(&r16, &outv));
            assert(outv == (i16)(cycle * 16u + (u32)k));
        }
    }
    assert(r16.overruns == 100u && r16.produced == 1600u && r16.consumed == 1600u);

    u8 st8[8];
    ebm_spsc_u8_t r8;
    assert(ebm_spsc_u8_init(&r8, st8, 8u));
    u8 b8 = 0u;
    assert(!ebm_spsc_u8_pop(&r8, &b8) && r8.underruns == 1u);
    for (u32 i = 0u; i < 64u; ++i) {
        assert(ebm_spsc_u8_push(&r8, (u8)(i * 3u)));
        assert(ebm_spsc_u8_pop(&r8, &b8) && b8 == (u8)(i * 3u));
    }
    assert(r8.consumed == 64u);

    /* 5. Stereo from the same samples, and the I2S ring: a DMA that plays block after block, and a program that looks after it at
     *    random times. It gets every block that has been played, in order, and never one that still has to be. */
    i16 mono[96], both[192];
    ebm_synth_init(&s1, 16000u);
    ebm_synth_demo_step(&s1);
    s2 = s1;
    ebm_synth_render_i16(&s1, mono, 96u);
    ebm_synth_render_stereo(&s2, both, 96u);
    for (u32 i = 0u; i < 192u; ++i) assert(both[i] == mono[i / 2u]);

    static i16 sound[EBM_I2S_BLOCKS][2 * 1023];
    ebm_i2s_ring_t ring;
    assert(!ebm_i2s_ring_link(&ring, sound[0], 0u) && !ebm_i2s_ring_link(&ring, sound[0], 4096u));
    assert(!ebm_i2s_ring_link(&ring, sound[0], 510u) && !ebm_i2s_ring_link(&ring, NULL, 512u));
    assert(ebm_i2s_ring_link(&ring, sound[0], sizeof sound[0])); /* 4,092 bytes, the largest block */
    for (u32 i = 0u; i < EBM_I2S_BLOCKS; ++i) {
        assert(ring.desc[i].ctrl == (EBM_BIT(31) | EBM_BIT(30) | (4092u << 12) | 4092u)); /* each one reports its end */
        assert(ring.desc[i].buf == (u32)(uptr)sound[i]);
        assert(ring.desc[i].next == (u32)(uptr)&ring.desc[(i + 1u) % EBM_I2S_BLOCKS]);
    }
    u32 rng = 1u, played = 0u, filled = EBM_I2S_BLOCKS; /* the silent ones from the start count as filled */
    for (u32 round = 0u; round < 10000u; ++round) {
        played += xorshift32(&rng) % EBM_I2S_BLOCKS;
        if (played == 0u) continue;
        for (i16 *block; (block = ebm_i2s_ring_take(&ring, (u32)(uptr)&ring.desc[(played - 1u) % EBM_I2S_BLOCKS])) != NULL; ++filled) {
            assert(filled < played + EBM_I2S_BLOCKS && block == sound[filled % EBM_I2S_BLOCKS]);
        }
        assert(filled == played + EBM_I2S_BLOCKS);
    }
    printf("PILLAR3_AUDIO_SPSC_PASS\n");
}

static void test_pillar4_radio_inspect(void)
{
    /* 1. Clock ratio estimation (pure 32-bit binary division vs 64-bit reference). */
    assert(ebm_clk_est_hz(40000000u, 64u, 78125u) == 32768u);
    assert(ebm_clk_est_hz(40000000u, 64u, 17066u) == (u32)((40000000ULL * 64ULL) / 17066ULL));
    assert(ebm_clk_est_hz(40000000u, 64u, 320u) == 8000000u);
    assert(ebm_clk_est_hz(40000000u, 0u, 100u) == 0u);
    assert(ebm_clk_est_hz(40000000u, 64u, 0u) == 0u);

    /* 2. SAR ADC thermal noise-floor statistics. */
    u16 flat[16];
    for (u32 i = 0u; i < 16u; ++i) flat[i] = 2048u;
    ebm_sar_stats_t st;
    assert(ebm_sar_compute_stats(flat, 16u, 0u, &st) == 1);
    assert(st.valid == 1u && st.min_code == 2048u && st.max_code == 2048u);
    assert(st.mean_q8 == (2048u << 8) && st.var_q8 == 0u);

    u16 alt[64];
    for (u32 i = 0u; i < 64u; ++i) alt[i] = (i & 1u) ? 2056u : 2040u;
    assert(ebm_sar_compute_stats(alt, 64u, 3u, &st) == 1);
    assert(st.min_code == 2040u && st.max_code == 2056u);
    assert(st.mean_q8 == (2048u << 8) && st.var_q8 == (64u << 8)); /* sigma=8 -> var=64 */
    assert(ebm_sar_compute_stats(alt, 63u, 0u, &st) == 0); /* non-pow2 rejected */
    assert(ebm_sar_compute_stats(alt, 1u, 0u, &st) == 0);

    /* 3. Space Observatory RX-only capture-ring contract (1 valid + 10 fail-closed rejects). */
    ebm_clk_inspect_t clk;
    memset(&clk, 0, sizeof clk);
    clk.cali_slow_val = 17066u;
    clk.tsens_raw = 52u;
    clk.tx_touched = 0u;

    ebm_rx_ring_desc_t desc;
    assert(ebm_rx_ring_init_sar_desc(&desc, 0x3fca4000u, 2048u, 4u, 20000u, &clk) == 1);
    assert(ebm_rx_ring_validate(&desc) == 1);

    ebm_rx_ring_desc_t bad;
    bad = desc; bad.magic ^= 1u;                               assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.flags &= ~EBM_RX_FLAG_RX_ONLY;             assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.flags |= EBM_RX_FLAG_CLOSED_PHY;           assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.tx_reg_count = 1u;                         assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.sample_kind = (u32)EBM_RX_KIND_NONE;       assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.ring_bus_addr = 0x3fca4004u;               assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.block_bytes = 4096u;                       assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.block_bytes = 1022u;                       assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.block_count = 3u;                          assert(!ebm_rx_ring_validate(&bad));
    bad = desc; bad.sample_rate_hz = 16000000u;                assert(!ebm_rx_ring_validate(&bad));
    /* Baseband IQ explicit kind accepts 16 MS/s when still RX-only & open-boundary. */
    bad = desc; bad.sample_kind = (u32)EBM_RX_KIND_BASEBAND_IQ;
    bad.sample_rate_hz = 16000000u;
    assert(ebm_rx_ring_validate(&bad) == 1);
    printf("PILLAR4_RADIO_PASS\n");
}

typedef struct {
    u8 *buf;
    u32 len;
    u32 cap;
} mem_sink_t;

static void mem_sink_write(void *ctx, u8 b)
{
    mem_sink_t *m = (mem_sink_t *)ctx;
    assert(m->len < m->cap);
    m->buf[m->len++] = b;
}

static void test_ebm1_telemetry(const char *ebm1_dump_path)
{
    u8 wire[4096];
    mem_sink_t sink = { wire, 0u, sizeof wire };
    ebm_stream_out_t st;
    ebm_stream_init(&st, mem_sink_write, &sink);

    ebm_synth_t synth;
    ebm_synth_init(&synth, 16000u);
    ebm_synth_demo_step(&synth);
    i16 blk[128];
    ebm_synth_render_i16(&synth, blk, 128u);
    assert(ebm_stream_emit_i16(&st, blk, 128u) == 1);
    ebm_synth_render_i16(&synth, blk, 128u);
    assert(ebm_stream_emit_i16(&st, blk, 128u) == 1);
    assert(ebm_stream_close(&st, 1) == 1);
    assert(ebm_stream_emit_i16(&st, blk, 16u) == 0); /* closed stream refuses new frames */
    assert(sink.len == (28u + 256u) * 2u + (28u + 25u));

    if (ebm1_dump_path) {
        FILE *fp = fopen(ebm1_dump_path, "wb");
        assert(fp != NULL);
        assert(fwrite(wire, 1u, sink.len, fp) == sink.len);
        fclose(fp);
    }
    printf("TELEMETRY_EBM1_PASS bytes=%u\n", sink.len);
}

int main(int argc, char **argv)
{
    const char *frame_path = NULL;
    const char *ebm1_path = NULL;
    for (int i = 1; i + 1 < argc; i += 2) {
        if (strcmp(argv[i], "--dump-frame") == 0) frame_path = argv[i + 1];
        else if (strcmp(argv[i], "--dump-ebm1") == 0) ebm1_path = argv[i + 1];
    }
    test_pillar1_gfx(frame_path);
    test_pillar2_i2c();
    test_pillar3_audio_and_spsc();
    test_pillar4_radio_inspect();
    test_ebm1_telemetry(ebm1_path);
    printf("ALL_PILLAR_TESTS_OK\n");
    return 0;
}
