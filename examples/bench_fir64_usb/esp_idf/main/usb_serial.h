/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* USB Serial/JTAG: ESP-IDF's driver with a large or a very small buffer, and an interrupt of our own. Part of main.c. */
#include "driver/usb_serial_jtag.h"
#include "esp_idf_version.h"
#include "soc/usb_serial_jtag_reg.h"

#define OTG     0
#define USB     "driver"
#define PROGRAM "FIR64 esp-idf serial "

/* ---- ESP-IDF's driver ---- */

static void driver_on(u32 buffer)
{
    usb_serial_jtag_driver_config_t config = { .tx_buffer_size = buffer, .rx_buffer_size = 256 };
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 2, 0)
    config.intr_priority = 3; /* before v6.2, the driver always takes a low one */
#endif
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&config)); /* its interrupt comes to this core, 0 */
}

/* One frame. Returns 0 if the PC has not read for 3 s. */
static IRAM_ATTR int driver_send(const bench_frame_t *f) { return usb_serial_jtag_write_bytes(f, BENCH_BYTES, pdMS_TO_TICKS(3000)) == BENCH_BYTES; }

static void driver_drain(void) { usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(3000)); }

/* ---- The same driver with a transmit buffer of less than 64 bytes ----
 *
 * Its interrupt takes what is there, up to 64 bytes, so a packet is never full. All pieces have to be as long as the buffer, also across two frames: after a
 * shorter one, each of the next would lie around the end of the buffer and take two packets. The next piece has to be there before the PC asks again. This runs
 * on core 0, which has nothing else to do. */

static IRAM_ATTR void send_piece(const u8 *p, u32 n)
{
    while (usb_serial_jtag_write_bytes(p, n, pdMS_TO_TICKS(1000)) != (int)n) {}
}

static IRAM_ATTR void send_pieces(void)
{
    u8 mixed[64];
    u32 have = 0u; /* bytes in mixed[]: the end of the frame before */
    while (finished != jobs || sent != made) {
        for (; sent != made; ++sent, xTaskNotifyGive(worker)) {
            const bench_frame_t *f = &slot[sent % SLOTS];
            const u8 *p = (const u8 *)f, *end = p + BENCH_BYTES;
            if (have) {
                memcpy(mixed + have, p, piece - have);
                p += piece - have;
                send_piece(mixed, piece);
            }
            for (; p + piece <= end; p += piece) send_piece(p, piece);
            have = (u32)(end - p);
            if (have && f->kind == BENCH_REPORT) send_piece(p, have);
            else memcpy(mixed, p, have);
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }
}

/* ---- An interrupt of our own, with 63 bytes per packet ---- */

static u32 at; /* bytes of the frame `sent` that are gone */
static intr_handle_t own;

static IRAM_ATTR void fill_packet(void *unused)
{
    (void)unused;
    BaseType_t woken = pdFALSE;
    if (sent == made) { /* Nothing to send. The request stays pending: more() lets it through again, and ESP-IDF's driver also needs it to start. */
        REG_CLR_BIT(USB_SERIAL_JTAG_INT_ENA_REG, USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
        return;
    }
    REG_WRITE(USB_SERIAL_JTAG_INT_CLR_REG, USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_CLR);
    if (!(REG_READ(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) return;
    for (u32 left = 63u; left && sent != made;) {
        const u8 *p = (const u8 *)&slot[sent % SLOTS] + at;
        u32 n = BENCH_BYTES - at;
        if (n > left) n = left;
        for (const u8 *end = p + n; p != end; ++p) REG_WRITE(USB_SERIAL_JTAG_EP1_REG, *p);
        left -= n;
        at += n;
        if (at == BENCH_BYTES) {
            at = 0u;
            ++sent;
            vTaskNotifyGiveFromISR(worker, &woken);
        }
    }
    REG_WRITE(USB_SERIAL_JTAG_EP1_CONF_REG, USB_SERIAL_JTAG_WR_DONE);
    if (woken) portYIELD_FROM_ISR();
}

static portMUX_TYPE ours = portMUX_INITIALIZER_UNLOCKED;

/* There is another frame in slot[]. */
static inline void more(int how)
{
    if (how == DRIVER_SMALL) {
        xTaskNotifyGive(boss);
    } else {
        portENTER_CRITICAL(&ours);
        REG_SET_BIT(USB_SERIAL_JTAG_INT_ENA_REG, USB_SERIAL_JTAG_SERIAL_IN_EMPTY_INT_ENA);
        portEXIT_CRITICAL(&ours);
    }
}

static void change_to(int how)
{
    if (own) {
        esp_intr_free(own);
        own = NULL;
    } else {
        driver_drain();
        usb_serial_jtag_driver_uninstall();
    }
    at = 0u;
    if (how == INTERRUPT) ESP_ERROR_CHECK(esp_intr_alloc(ETS_USB_SERIAL_JTAG_INTR_SOURCE, ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM, fill_packet, NULL, &own));
    else driver_on(how == DRIVER_SMALL ? piece : SLOTS * BENCH_BYTES);
}

static void obey(u8 letter);

static void usb_serve(void)
{
    static const char hello[] = PROGRAM "ready\n";
    driver_on(SLOTS * BENCH_BYTES);
    for (;;) {
        u8 letter;
        if (usb_serial_jtag_read_bytes(&letter, 1, pdMS_TO_TICKS(500)) == 1) obey(letter);
        else if (usb_serial_jtag_wait_tx_done(0) == ESP_OK) usb_serial_jtag_write_bytes(hello, sizeof hello - 1u, 0);
    }
}
