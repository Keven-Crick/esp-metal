/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Moving pictures on a display. draw() describes one picture, and main() shows one after the other, as fast as the display takes
 * them. On the Waveshare ESP32-S3-Touch-AMOLED-1.8 V2 the ball follows your finger. Without a display the program draws all the
 * same, and tells the PC how long that takes. */
#include "ebm_screen.h"
#include "i2c_devices.h"

/* 1: an SPI display with the controller ST7789 and 240 x 320 pixels, on these pins. ebm_panel_preset_ili9341 is for the ILI9341. */
#define SPI_DISPLAY 0
enum { CS = 10, SCK = 12, MOSI = 11, DC = 13, RST = 14 };

#define ROWS  32 /* height of the two strips that the picture is drawn in */
#define BARS  16
#define BALL  64 /* pixels */
#define CLEAR 0xf81fu /* pixels of this colour are not drawn */

static u16 strips[2 * 368 * ROWS] __attribute__((aligned(16))), ball[BALL * BALL] __attribute__((aligned(16)));
static i32 x = 40, y = 120, right = 3, down = 2; /* the ball and its speed, in pixels per picture */
static u32 picture;
static ebm_panel_t panel;
static ebm_screen_t screen;

/* 0 to 255 and back, again and again. */
static u32 wave(u32 n) { return n & 256u ? 255u - (n & 255u) : n & 255u; }

/* All colours of the rainbow, from 0 to 767. */
static u16 rainbow(u32 n)
{
    const u8 more = (u8)n, less = (u8)(255u - more);
    n = n / 256u % 3u;
    return n == 0u ? ebm_rgb565(less, more, 0u) : n == 1u ? ebm_rgb565(0u, less, more) : ebm_rgb565(more, 0u, less);
}

/* Your picture. It is called for every strip, and draws as if the whole screen were in memory. */
static void draw(ebm_fb_t *fb)
{
    const i32 w = panel.width, h = panel.height;
    ebm_gfx_fill_rect(fb, 0, 0, w, h, 0u);
    for (i32 i = 0; i < BARS; i++) {
        const i32 high = h / 16 + (i32)wave(3u * picture + 40u * (u32)i) * h / 640;
        ebm_gfx_fill_rect(fb, i * w / BARS + 2, h - high, w / BARS - 4, high, rainbow(48u * (u32)i + picture));
    }
    ebm_gfx_draw_text_scaled(fb, 16, 24, "Hello!", 6, 0xffffu);
    ebm_gfx_draw_number(fb, 16, 84, picture, 3, 0x8410u);
    ebm_gfx_blit_colorkey(fb, x, y, ball, BALL, BALL, BALL, CLEAR);
}

int main(void)
{
    int display;
    if (SPI_DISPLAY) {
        ebm_panel_preset_st7789(&panel, CS, SCK, MOSI, DC, RST);
        display = ebm_panel_init(&panel);
    } else {
        display = ebm_panel_start_amoled18(&panel);
    }
    if (!ebm_screen_init(&screen, &panel, display, strips, ROWS)) { text("ROWS is too large\n"); halt(); }

    for (i32 i = 0; i < BALL * BALL; i++) {
        const i32 dx = 2 * (i % BALL) + 1 - BALL, dy = 2 * (i / BALL) + 1 - BALL, d = dx * dx + dy * dy; /* from the middle */
        const u8 light = (u8)(255 - d / 24);
        ball[i] = d > BALL * BALL ? CLEAR : ebm_rgb565(255u, light, light);
    }

    for (;; picture++) {
        for (ebm_fb_t *part; (part = ebm_screen_next(&screen)) != NULL;) draw(part);
        ebm_screen_report(&screen);

        ebm_touch_pt_t finger;
        if (display && ebm_touch_read(EBM_I2C_ADDR_CST816, panel.width, panel.height, &finger) == EBM_I2C_OK && finger.pressed) {
            x = finger.x - BALL / 2;
            y = finger.y - BALL / 2;
            continue;
        }
        x += right;
        y += down;
        if (x <= 0) right = 3;
        if (y <= 0) down = 2;
        if (x >= panel.width - BALL) right = -3;
        if (y >= panel.height - BALL) down = -2;
    }
}
