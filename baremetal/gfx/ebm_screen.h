/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Pictures that do not fit into RAM: they are drawn from top to bottom in strips, into two buffers. While DMA sends one strip to the
 * display, the program already draws the next. */
#ifndef EBM_SCREEN_H
#define EBM_SCREEN_H

#include "ebm_gfx.h"
#include "qspi_display.h"

#define EBM_SCREEN_DESCS 8u /* DMA descriptors, so a strip has at most 32,736 bytes */

typedef struct {
    u32 pictures;    /* finished since the last report */
    u32 draw_cycles; /* CPU cycles that the program took to draw them */
    u32 errors;      /* strips that did not get to the display, since the start */
    u32 checksum;    /* of the first picture: checksum = 31 * checksum + pixel, from the top left */
    /* The rest is private. */
    const ebm_panel_t *panel;
    int connected, drawing, sending, checked;
    u32 since, second;
    ebm_strip_t strips;
    ebm_fb_t part;
    ebm_gdma_tx_desc_t list[EBM_SCREEN_DESCS];
} ebm_screen_t;

/* pixels has room for two strips of panel->width x rows pixels. It has to be in internal RAM, and 16-byte aligned for the vector unit,
 * which is switched on for the CPU that calls this. With connected = 0 nothing is sent, for a board without a display. Returns 0 if a
 * strip is too large. */
int ebm_screen_init(ebm_screen_t *s, const ebm_panel_t *panel, int connected, u16 *pixels, i32 rows);

/* The next strip to draw, or NULL after the last one of a picture. Asking for a strip sends the one before:
 *     for (ebm_fb_t *part; (part = ebm_screen_next(&screen)) != NULL;) draw(part);
 * draw() works as if the whole screen were in memory, and what lies outside of the strip is cut off. It has to fill all of it, because
 * an older strip is still in there. After NULL the display has everything, and the bus is free for other commands. */
ebm_fb_t *ebm_screen_next(ebm_screen_t *s);

/* Call it after every picture. Once per second it tells the PC, if one listens, how many pictures there were, how long the program took
 * to draw one, the errors and the checksum: "761 fps, 1307 us, 0 err, sum=ad094e00". It never waits for the PC. A program that always
 * begins in the same way has the same checksum on every board. */
void ebm_screen_report(ebm_screen_t *s);

#endif
