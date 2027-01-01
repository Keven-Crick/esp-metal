/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* gfx/screen.c with a display that fetches its pixels as late as it may: at the moment when the program waits for it. So a strip that
 * is drawn into while it is being sent is noticed. Then its report through the real core/serial.c, to a PC that comes and goes. And the
 * large text and the numbers of gfx/gfx.c. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ebm_screen.h"

/* The USB port of the S3 takes the place of its registers. */
#define S3
#include "../core/ebm.h"
#undef REG
#define REG(address) (*port(address))
static volatile u32 *port(u32 address);
#include "../core/serial.c"

#define WIDTH  368
#define HEIGHT 480

static u16 glass[WIDTH * HEIGHT]; /* what the display shows */
static u16 before[WIDTH * 44];    /* the strip that is on its way, as it was at the start */
static const u16 *sending;
static u32 at, size, starts, waits, bad_start, bad_wait, now;
static u32 fetches;      /* the PC fetches so many more packets, then nobody listens */
static char heard[4096]; /* what it got */
static u32 heard_bytes, came;

u32 cycles(void)
{
    return now += 7u;
}

void halt(void) { abort(); }

/* The port holds one packet until the PC fetches it. What the program wrote shows at its next access. */
static volatile u32 *port(u32 address)
{
    static volatile u32 value;
    static u32 last, bytes;
    static int handed_over;
    static char packet[64];
    if (last == USB && value < 256u) {
        assert(!handed_over && bytes < sizeof packet);
        packet[bytes++] = (char)value;
    }
    if (last == USB + 4u && value == 1u) handed_over = 1;
    if (handed_over && fetches) {
        assert(heard_bytes + bytes < sizeof heard);
        if (!heard_bytes) came = now;
        else assert(heard_bytes > 1u || now - came > CPU_MHZ * 200000u); /* the empty line, and then nothing for 0.2 s */
        memcpy(heard + heard_bytes, packet, bytes);
        heard_bytes += bytes;
        bytes = 0u;
        handed_over = 0;
        --fetches;
    }
    now += CPU_MHZ; /* 1 us */
    last = address;
    value = address == USB ? 256u : handed_over ? 0u : 2u;
    return &value;
}

int ebm_panel_start_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h, const u16 *pixels,
                               ebm_gdma_tx_desc_t *descs, u32 max_descs)
{
    assert(!sending && descs && x0 == 0u && w == p->width && y0 + h <= p->height);
    assert(2u * w * h <= max_descs * EBM_SPI_DESC_MAX_BYTES);
    if (++starts == bad_start) return 0;
    at = (u32)y0 * w;
    size = 2u * w * h;
    sending = pixels;
    memcpy(before, pixels, size);
    return 1;
}

int ebm_spi_disp_wait_dma(void)
{
    assert(sending && memcmp(before, sending, size) == 0);
    memcpy(glass + at, sending, size);
    sending = NULL;
    return ++waits != bad_wait;
}

static void draw(ebm_fb_t *fb, i32 w, i32 h, u32 picture)
{
    ebm_gfx_fill_rect(fb, 0, 0, w, h, (u16)(0x1234u + 77u * picture));
    for (i32 i = 0; i < 9; ++i) ebm_gfx_fill_rect(fb, 31 * i - 5, 47 * i + (i32)picture, 40, 60, (u16)(0x0821u * (u32)i + picture));
    ebm_gfx_draw_text_scaled(fb, -9, 20, "Strips", 5, 0xffffu);
    ebm_gfx_draw_number(fb, 60, h - 50, picture * 1000000007u, 4, 0x07e0u);
}

static void test_screen(i32 w, i32 h, i32 rows)
{
    static u16 pixels[2 * WIDTH * 44] __attribute__((aligned(16))), whole[WIDTH * HEIGHT];
    const ebm_panel_t panel = { .width = (u16)w, .height = (u16)h };
    const u32 strips = (u32)((h + rows - 1) / rows);
    ebm_screen_t s;
    ebm_fb_t all;
    assert(ebm_fb_init(&all, whole, w, h, w));
    for (int connected = 0; connected < 2; ++connected) {
        starts = waits = bad_start = bad_wait = 0u;
        memset(glass, 0, sizeof glass);
        assert(ebm_screen_init(&s, &panel, connected, pixels, rows));
        for (u32 picture = 0u; picture < 5u; ++picture) {
            u32 n = 0u;
            for (ebm_fb_t *part; (part = ebm_screen_next(&s)) != NULL; ++n) draw(part, w, h, picture);
            assert(n == strips && !sending); /* after the picture, the bus is free */
            draw(&all, w, h, picture);
            for (i32 i = 0; i < w * h; ++i) assert(glass[i] == (connected ? ebm_rgb565_bswap(whole[i]) : 0u));
        }
        assert(starts == (connected ? 5u * strips : 0u) && waits == starts);
        assert(s.pictures == 5u && s.errors == 0u && s.draw_cycles == 7u * 5u * strips);
        u32 sum = 0u;
        draw(&all, w, h, 0u);
        for (i32 i = 0; i < w * h; ++i) sum = 31u * sum + whole[i];
        assert(s.checksum == sum); /* of the first picture, with and without a display */
    }
    /* One strip that does not start and one that does not arrive: both count, and later pictures are complete again. */
    bad_start = starts + 2u;
    bad_wait = waits + 4u;
    for (u32 picture = 5u; picture < 11u; ++picture)
        for (ebm_fb_t *part; (part = ebm_screen_next(&s)) != NULL;) draw(part, w, h, picture);
    draw(&all, w, h, 10u);
    for (i32 i = 0; i < w * h; ++i) assert(glass[i] == ebm_rgb565_bswap(whole[i]));
    assert(s.pictures == 11u && s.errors == 2u);
}

/* An empty line, the start-up text, and one line per second. The PC fetches a few packets, leaves, and is back after 10 seconds. That may
 * neither hold up the program nor cost a byte of the text. 4,294,967,296 clock cycles are 17.9 seconds, so the clock starts over here. */
static void test_report(u32 packets)
{
    static u16 pixels[2 * 16 * 8] __attribute__((aligned(16)));
    const ebm_panel_t panel = { .width = 16u, .height = 16u };
    const u32 second = CPU_MHZ * 1000000u;
    char start_up[1100];
    ebm_screen_t s;
    used = waited = heard_bytes = 0u;
    fetches = packets;
    save_log();
    for (u32 i = 0u; i < sizeof start_up; ++i) put((u8)(start_up[i] = (char)(i % 50u == 49u ? '\n' : 'a' + i % 23u)));
    assert(ebm_screen_init(&s, &panel, 0, pixels, 8));
    s.errors = ~0u; /* the longest number still has to fit into the one packet */
    now += second;
    ebm_screen_report(&s); /* before the first picture there is nothing to say */
    for (u32 i = 1u; i <= 25u * 50u; ++i) {
        if (i == 10u * 50u) fetches = ~0u;
        for (ebm_fb_t *part; (part = ebm_screen_next(&s)) != NULL;) {
            ebm_gfx_fill_rect(part, 0, 0, 16, 16, 1u);
            now += second / 1000u; /* 2 strips of 1 ms */
        }
        now += second / 50u - 2u * (second / 1000u);
        const u32 begin = now;
        ebm_screen_report(&s);
        if (now - begin >= second / 1000u) {
            fprintf(stderr, "after %u packets to the PC, the program stood still for %u ms\n", packets, (now - begin) / (second / 1000u));
            abort();
        }
    }
    (void)*port(USB + 4u);
    heard[heard_bytes] = '\0';
    assert(heard_bytes > sizeof start_up && heard[0] == '\n' && memcmp(heard + 1, start_up, sizeof start_up) == 0);
    u32 lines = 0u;
    for (char *l = strtok(heard + 1 + sizeof start_up, "\n"); l; l = strtok(NULL, "\n"), ++lines) {
        assert(strncmp(l, "50 fps, ", 8) == 0 || strncmp(l, "49 fps, ", 8) == 0);
        assert(strlen(l) < 60u && strncmp(l + 8, "2000 us, 4294967295 err, sum=", 29) == 0);
    }
    assert(lines >= 14u && lines <= 25u);
}

static void test_text(void)
{
    static const char *const words[] = { "Ab9?", "\x7f\n\xff~", "" }; /* what is not in the font becomes a question mark */
    for (u32 k = 0u; k < 3u; ++k) {
        u16 small[40 * 8] = { 0 }, big[120 * 24] = { 0 };
        ebm_fb_t a, b;
        assert(ebm_fb_init(&a, small, 40, 8, 40) && ebm_fb_init(&b, big, 120, 24, 120));
        for (u32 i = 0u; words[k][i]; ++i) ebm_gfx_draw_char(&a, 8 * (i32)i, 0, words[k][i], 0xabcdu, 0u, 1);
        ebm_gfx_draw_text_scaled(&b, 0, 0, words[k], 3, 0xabcdu);
        for (u32 i = 0u; i < 120u * 24u; ++i) assert(big[i] == small[i / 120u / 3u * 40u + i % 120u / 3u]);
    }
    static const u32 values[] = { 0u, 7u, 10u, 4294967295u };
    static const char *const digits[] = { "0", "7", "10", "4294967295" };
    for (u32 k = 0u; k < 4u; ++k) {
        u16 x[100 * 16] = { 0 }, y[100 * 16] = { 0 };
        ebm_fb_t a, b;
        assert(ebm_fb_init(&a, x, 100, 16, 100) && ebm_fb_init(&b, y, 100, 16, 100));
        assert(ebm_gfx_draw_number(&a, 3, 2, values[k], 1, 0x1111u) == 3 + 8 * (i32)strlen(digits[k]));
        ebm_gfx_draw_text(&b, 3, 2, digits[k], 0x1111u, 0u, 1);
        assert(memcmp(x, y, sizeof x) == 0);
    }
}

int main(void)
{
    test_screen(368, 448, 32);
    test_screen(320, 480, 32); /* an odd number of strips: the last one and the first one share a buffer */
    test_screen(240, 320, 13);
    test_screen(170, 320, 44);
    test_screen(128, 64, 64);  /* the whole screen is one strip */
    const ebm_panel_t wide = { .width = 368u, .height = 448u };
    static u16 few[8];
    ebm_screen_t s;
    assert(ebm_screen_init(&s, &wide, 1, few, 44) && !ebm_screen_init(&s, &wide, 1, few, 45)); /* 32,736 bytes are the limit */
    assert(!ebm_screen_init(&s, &wide, 1, few, 0) && !ebm_screen_init(&s, NULL, 1, few, 8) && !ebm_screen_init(&s, &wide, 1, NULL, 8));
    for (u32 packets = 0u; packets < 25u; ++packets) test_report(packets);
    test_text();
    printf("SCREEN_PASS\n");
    return 0;
}
