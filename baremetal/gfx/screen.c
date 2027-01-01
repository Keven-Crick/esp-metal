/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm_screen.h"

#if defined(EBM_HOST)
/* The test plays the chip. */
u32 cycles(void);
int can_print(void);
void text(const char *);
void number(u32);
void line(const char *, u32);
#endif

int ebm_screen_init(ebm_screen_t *s, const ebm_panel_t *panel, int connected, u16 *pixels, i32 rows)
{
    if (!s || !panel || !pixels || rows <= 0) return 0;
    const u32 size = (u32)panel->width * (u32)rows;
    if (size > EBM_SCREEN_DESCS * EBM_SPI_DESC_MAX_BYTES / 2u) return 0;
    ebm_gfx_pie_enable();
    s->pictures = s->draw_cycles = s->errors = s->checksum = 0u;
    s->panel = panel;
    s->connected = connected;
    s->drawing = s->sending = s->checked = 0;
    s->second = cycles();
    return ebm_strip_init(&s->strips, pixels, pixels + size, panel->width, panel->height, rows);
}

static void wait(ebm_screen_t *s)
{
    if (s->sending && !ebm_spi_disp_wait_dma()) s->errors++;
    s->sending = 0;
}

ebm_fb_t *ebm_screen_next(ebm_screen_t *s)
{
    ebm_fb_t *part = &s->part;
    if (s->drawing) {
        const u32 size = (u32)(part->width * part->height);
        s->draw_cycles += cycles() - s->since;
        for (u32 i = 0u; !s->checked && i < size; ++i) s->checksum = 31u * s->checksum + part->pixels[i];
        if (s->connected) {
            ebm_gfx_bswap_span(part->pixels, size); /* the display wants the high byte first */
            wait(s);
            s->sending = ebm_panel_start_window_dma(s->panel, 0u, (u16)part->origin_y, (u16)part->width, (u16)part->height,
                                                    part->pixels, s->list, EBM_SCREEN_DESCS);
            if (!s->sending) s->errors++;
        }
    }
    s->drawing = ebm_strip_next(&s->strips, part, NULL);
    if (s->drawing) {
        s->since = cycles();
        return part;
    }
    wait(s);
    ebm_strip_reset(&s->strips);
    s->pictures++;
    s->checked = 1;
    return NULL;
}

void ebm_screen_report(ebm_screen_t *s)
{
    const u32 second = CPU_MHZ * 1000000u;
    const int ready = can_print(); /* asked after every picture, because the first calls send the start-up text */
    if (s->pictures == 0u || cycles() - s->second < second) return;
    if (ready) {
        number(s->pictures);
        text(" pictures/s, ");
        number(s->draw_cycles / s->pictures / CPU_MHZ);
        text(" us each, "); /* the whole line fits into one USB packet, so it goes out without waiting */
        number(s->errors);
        line(" errors, checksum", s->checksum);
    }
    s->second += second;
    s->pictures = s->draw_cycles = 0u;
}
