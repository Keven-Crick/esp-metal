/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* A small game: collect the coins in the maze. Steer with w, a, s and d on the PC, or by touching the screen of a Waveshare
 * ESP32-S3-Touch-AMOLED-1.8 V2. Other boards with an ESP32-S3 run it without a picture, and tell the PC how fast they draw. To make
 * it yours, change the level, the pictures and step(). */
#include "ebm_audio.h"
#include "ebm_screen.h"
#include "i2c_devices.h"

#define TILE  48 /* pixels: 8 x 8 dots, each of them 6 x 6 */
#define SPEED 4  /* pixels per step. TILE has to be a multiple of it */
#define STEP  (CPU_MHZ * 1000000u / 60u) /* CPU cycles from one step to the next: 60 steps per second */
#define ROWS  32 /* height of the two strips that the picture is drawn in */
#define SOUND 0  /* 1: on an I2S amplifier on these pins. The Waveshare board needs GPIO1 to 12, 14 to 16, 21, 45 and 46 itself */
static const ebm_i2s_cfg_t amplifier = { .sample_rate_hz = 16000u, .pin_bck = 17u, .pin_ws = 18u, .pin_dout = 47u, .pin_mclk = -1 };

enum { W = 19, H = 7 };
static const char level[H][W + 1] = { /* # is a wall and o a coin. The border has to be a wall */
    "###################",
    "#   o #   #   o   #",
    "# ### # # # ##### #",
    "# #   o #   #   o #",
    "# # ##### ### ### #",
    "#o    #     o #   #",
    "###################",
};

/* 8 x 8 dots in two colours. What has the colour CLEAR is not drawn. */
#define RGB(r, g, b) ((r) >> 3 << 11 | (g) >> 2 << 5 | (b) >> 3)
#define CLEAR RGB(255, 0, 255)
enum { FLOOR, WALL, COIN, HERO, PICTURES };
static const struct { u8 dots[8]; u16 on, off; } art[PICTURES] = {
    [FLOOR] = { { 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00 }, RGB(40, 56, 88), RGB(8, 12, 24) },
    [WALL]  = { { 0xfe, 0xfe, 0xfe, 0x00, 0xef, 0xef, 0xef, 0x00 }, RGB(48, 88, 224), RGB(16, 32, 96) },
    [COIN]  = { { 0x00, 0x18, 0x3c, 0x2c, 0x2c, 0x3c, 0x18, 0x00 }, RGB(255, 208, 48), RGB(8, 12, 24) },
    [HERO]  = { { 0x3c, 0x7e, 0xdb, 0xff, 0xbd, 0xc3, 0x7e, 0x3c }, RGB(64, 232, 160), CLEAR },
};

static u16 pictures[PICTURES * TILE * TILE] __attribute__((aligned(16))), strips[2 * 368 * ROWS] __attribute__((aligned(16)));
static u8 map[H * W];
static i32 x = TILE, y = TILE, go, wish = 1; /* the hero in pixels. He goes, and wants to go: 1 right, -1 left, W down, -W up */
static u32 coins;
static ebm_panel_t panel;
static ebm_screen_t screen;
static ebm_synth_t synth;
static ebm_i2s_ring_t ring;
static i16 sound[EBM_I2S_BLOCKS][2 * 256];

static void step(void)
{
    if (x % TILE == 0 && y % TILE == 0) { /* he only turns when he is right on a tile */
        u8 *here = &map[y / TILE * W + x / TILE];
        if (*here == COIN) { /* the next one appears somewhere else */
            u32 i = cycles() % (H * W);
            while (map[i] != FLOOR) i = (i + 1u) % (H * W);
            map[i] = COIN;
            *here = FLOOR;
            coins++;
            ebm_synth_note_on(&synth, 0u, EBM_WAVE_SQUARE, 1568u, 20000u, 8192u, 6u, 0u, 16u, 128u);
        }
        go = here[wish] != WALL ? wish : here[go] != WALL ? go : 0;
    }
    x += SPEED * ((go == 1) - (go == -1));
    y += SPEED * ((go == W) - (go == -W));
}

static void draw(ebm_fb_t *fb)
{
    const i32 left = x + (TILE - panel.width) / 2, top = y + (TILE - panel.height) / 2; /* the hero stays in the middle */
    ebm_gfx_fill_rect(fb, 0, 0, panel.width, panel.height, 0u);
    ebm_gfx_draw_tilemap(fb, map, W, H, pictures, PICTURES, TILE, TILE, left, top);
    ebm_gfx_blit_colorkey(fb, x - left, y - top, pictures + HERO * TILE * TILE, TILE, TILE, TILE, CLEAR);
    ebm_gfx_draw_number(fb, 16, 16, coins, 4, 0xffffu);
}

int main(void)
{
    const int display = ebm_panel_start_amoled18(&panel);
    if (!ebm_screen_init(&screen, &panel, display, strips, ROWS)) { text("ROWS is too large\n"); halt(); }
    for (i32 i = 0; i < PICTURES * TILE * TILE; i++) { /* from dots to pixels */
        const i32 n = i / (TILE * TILE), row = i / TILE % TILE * 8 / TILE, dot = i % TILE * 8 / TILE;
        pictures[i] = art[n].dots[row] << dot & 0x80 ? art[n].on : art[n].off;
    }
    for (i32 i = 0; i < H * W; i++) map[i] = level[i / W][i % W] == '#' ? WALL : level[i / W][i % W] == 'o' ? COIN : FLOOR;
    ebm_synth_init(&synth, amplifier.sample_rate_hz);
    if (SOUND && ebm_i2s_tx_init(&amplifier)) ebm_i2s_ring_start(&ring, sound[0], sizeof sound[0]);

    for (u32 last = cycles();;) {
        for (ebm_fb_t *part; (part = ebm_screen_next(&screen)) != NULL;) draw(part);
        ebm_screen_report(&screen);
        for (; cycles() - last >= STEP; last += STEP) step();
        for (i16 *block; SOUND && (block = ebm_i2s_ring_next(&ring)) != NULL;) ebm_synth_render_stereo(&synth, block, 256u);
        for (u8 key; try_get(&key);) wish = key == 'w' ? -W : key == 'a' ? -1 : key == 's' ? W : key == 'd' ? 1 : wish;
        ebm_touch_pt_t finger;
        if (display && ebm_touch_read(EBM_I2C_ADDR_CST816, panel.width, panel.height, &finger) == EBM_I2C_OK && finger.pressed) {
            const i32 dx = finger.x - panel.width / 2, dy = finger.y - panel.height / 2; /* seen from the hero */
            wish = dx * dx > dy * dy ? (dx > 0 ? 1 : -1) : dy > 0 ? W : -W;
        }
    }
}
