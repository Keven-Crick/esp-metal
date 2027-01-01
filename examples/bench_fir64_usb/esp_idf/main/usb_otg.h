/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP-IDF's TinyUSB over the OTG controller of the ESP32-S3. Part of main.c. */
#include "class/vendor/vendor_device.h"
#include "esp_mac.h"
#include "esp_private/usb_phy.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "way_back.h"

#define OTG     1
#define USB     "tinyusb"
#define PROGRAM "FIR64 esp-idf otg "

/* The same USB device as with esp-metal: one vendor interface, EP1 IN and OUT, bulk. The serial number is the MAC address. */
static void otg_open(void)
{
    static const tusb_desc_device_t device = {
        .bLength = sizeof device, .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .idVendor = 0x1209, .idProduct = 0x0001,
        .bcdDevice = 0x0100, .iManufacturer = 0, .iProduct = 1, .iSerialNumber = 2, .bNumConfigurations = 1 };
    static const u8 configuration[] = { TUD_CONFIG_DESCRIPTOR(1, 1, 0, TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN, 0, 100), TUD_VENDOR_DESCRIPTOR(0, 0, 0x01, 0x81, 64) };
    static char serial[18];
    static const char *strings[] = { "\x09\x04", "ESP32-S3 OTG bulk", serial };
    u8 m[6];
    ESP_ERROR_CHECK(esp_efuse_mac_get_default(m));
    for (u32 i = 0u; i < 17u; ++i) serial[i] = i % 3u == 2u ? ':' : "0123456789ABCDEF"[m[i / 3u] >> (i % 3u ? 0u : 4u) & 15u];

    watchdog(LINK_SECONDS + 5u); /* from here on the way back is certain */
    const usb_phy_config_t phy_config = { .controller = USB_PHY_CTRL_OTG, .target = USB_PHY_TARGET_INT, .otg_mode = USB_OTG_MODE_DEVICE, .otg_speed = USB_PHY_SPEED_FULL };
    usb_phy_handle_t phy;
    ESP_ERROR_CHECK(usb_new_phy(&phy_config, &phy)); /* this is the switch */
    const u32 attached = RD(WRAP_CONF);
    WR(WRAP_CONF, attached | BOTH_LOW); /* for 0.1 s, so that every hub sees the old device go */
    tinyusb_config_t config = TINYUSB_DEFAULT_CONFIG();
    config.phy.skip_setup = true;
    config.task = TINYUSB_TASK_CUSTOM(4096, 21, 0);
    config.descriptor.device = &device;
    config.descriptor.string = strings;
    config.descriptor.string_count = 3;
    config.descriptor.full_speed_config = configuration;
    ESP_ERROR_CHECK(tinyusb_driver_install(&config));
    wait_ms(100);
    WR(WRAP_CONF, attached);
}

/* TinyUSB calls this after each transfer. Then its queue has room again. */
void tud_vendor_tx_cb(uint8_t interface, uint32_t bytes)
{
    (void)interface;
    (void)bytes;
    xTaskNotifyGive(worker);
}

/* One frame. Returns 0 if the PC has not read for 3 s. */
static IRAM_ATTR int driver_send(const bench_frame_t *f)
{
    const u8 *p = (const u8 *)f;
    for (u32 n = BENCH_BYTES; n;) {
        const u32 k = tud_vendor_write(p, n);
        p += k;
        n -= k;
        if (n && !ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3000))) return 0;
    }
    return 1;
}

static void driver_drain(void) { tud_vendor_write_flush(); }

/* Only USB Serial/JTAG has other ways than this one. */
static void more(int how) { (void)how; }
static void change_to(int how) { (void)how; }
static void send_pieces(void) {}

static void obey(u8 letter);

static void usb_serve(void)
{
    wait_ms(2000); /* esptool still has the port open when it starts this program */
    otg_open();
    const int64_t end = esp_timer_get_time() + LINK_SECONDS * 1000000ll;
    for (u8 letter = 0u; letter != 'Q' && esp_timer_get_time() < end; vTaskDelay(1)) {
        letter = 0u;
        if (tud_vendor_available() && tud_vendor_read(&letter, 1) == 1u && letter != 'Q') obey(letter);
    }
    otg_close();
}
