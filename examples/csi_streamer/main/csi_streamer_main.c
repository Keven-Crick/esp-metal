/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Optional companion for ESP-IDF, and not zero-SDK: Espressif's Wi-Fi library receives the packets and estimates the
 * channel. This file gives those estimates (CSI) to baremetal/dsp/rf_sense.c, the same file that the zero-SDK images use, and prints
 * the same SENSE1 lines for web/sense.html. For ESP32, ESP32-C3, ESP32-S3, ESP32-C5 and ESP32-C6.
 *
 * It follows one access point and only listens. Neither a station nor an access point is started here, so there is nothing that
 * would send a packet or confirm one. Status L2: built for all five chips, not yet run on any. */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "rf_sense.h"

#if !CONFIG_ESP_WIFI_CSI_ENABLED
#error "Turn on Component config > Wi-Fi > WiFi CSI. The CMakeLists.txt of this example does that for a new sdkconfig."
#endif

/* From -24 to 26 without 0 and 1. Every packet with OFDM has these. On some chips the first two places in the buffer are not valid.
 * They hold 0 and 1, or -26 and -25 in a channel of 40 MHz. */
#define SUBCARRIERS 49u
#define DWELL_MS    300u  /* survey: time per channel. Access points send a beacon every 102 ms */
#define SILENT_MS   5000u /* after this long without a packet, look for another sender */
#define PLACES      24u

/* A radio, and the kind of its packets. Beacons and data can leave an access point through different antennas, and then their
 * estimates differ. Mixed together, that would look like motion. */
typedef struct {
    uint8_t mac[6], format;
} sender_t;

typedef struct {
    sender_t from;
    uint32_t at_us;
    int8_t iq[2u * SUBCARRIERS];
} packet_t;

typedef struct {
    sender_t from;
    uint8_t channel;
    uint32_t packets;
} place_t;

static const uint8_t channels[] = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
#if CONFIG_SOC_WIFI_SUPPORT_5G
    36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 149, 153, 157, 161, 165,
#endif
};
static QueueHandle_t packets;
static rf_sense_t sensor;

/* Beacons, and data on the way from an access point to its clients. Phones and other clients move, access points do not. */
static bool from_access_point(const uint8_t *header)
{
    return header && (header[0] == 0x80 || ((header[0] & 0x0c) == 0x08 && (header[1] & 3) == 2));
}

/* Runs in the Wi-Fi task, so it only copies. If the queue is full, the packet is lost. The time stamps make that harmless. */
static void csi_received(void *context, wifi_csi_info_t *info)
{
    packet_t p;
    int8_t *out = p.iq;
    const int pairs = info->len / 2;
    (void)context;
    if (!info->buf || (pairs != 64 && pairs != 57 && pairs != 53) || !from_access_point(info->hdr)) return;
#if CONFIG_SOC_WIFI_HE_SUPPORT
    if (!info->rx_ctrl.rx_channel_estimate_info_vld) return;
    p.from.format = info->rx_ctrl.cur_bb_format;
    const bool lowest_first = info->rx_ctrl.second != 0; /* 40 MHz. At 5 GHz the library always takes a second channel */
#else
    p.from.format = info->rx_ctrl.sig_mode;
    const bool lowest_first = false;
#endif
    memcpy(p.from.mac, info->hdr + 10, sizeof p.from.mac); /* address 2: the radio that sent it */
    p.at_us = info->rx_ctrl.timestamp;
    for (int k = -24; k <= 26; ++k) {
        if (k == 0 || k == 1) continue;
        const int place = lowest_first ? pairs / 2 + k : k < 0 ? pairs + k : k; /* otherwise 0 is first and -1 is last */
        *out++ = info->buf[2 * place];
        *out++ = info->buf[2 * place + 1];
    }
    (void)xQueueSend(packets, &p, 0);
}

static void listen_only(void)
{
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    const wifi_promiscuous_filter_t filter = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA };
#if !CONFIG_SOC_WIFI_HE_SUPPORT /* ESP32, C3, S3: the legacy training field, which every packet has */
    const wifi_csi_config_t csi = { .lltf_en = true };
#elif CONFIG_SOC_WIFI_MAC_VERSION_NUM == 3 /* C5: the same, with 8 bits per value */
    const wifi_csi_config_t csi = { .enable = 1, .acquire_csi_legacy = 1, .acquire_csi_force_lltf = 1, .lltf_bit_mode = 1 };
#else /* C6: it cannot be asked for that field in an 802.11n packet, so those bring their own */
    const wifi_csi_config_t csi = { .enable = 1, .acquire_csi_legacy = 1, .acquire_csi_ht20 = 1 };
#endif
    init.nvs_enable = 0;    /* there are no Wi-Fi settings to keep. */
    (void)nvs_flash_init(); /* This only holds the radio's calibration. Without it the start takes longer */
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL)); /* no station and no access point: Espressif's mode for sniffers */
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE)); /* the time stamps are only exact without sleep */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_received, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

/* Listen on every channel, and take the sender with the most packets. */
static place_t survey(void)
{
    static place_t seen[PLACES];
    place_t best = { 0 };
    packet_t p;
    for (size_t c = 0; c < sizeof channels; ++c) {
        size_t n = 0;
        if (esp_wifi_set_channel(channels[c], WIFI_SECOND_CHAN_NONE) != ESP_OK) continue; /* the library does not offer it */
        xQueueReset(packets);
        const TickType_t start = xTaskGetTickCount();
        while (xTaskGetTickCount() - start < pdMS_TO_TICKS(DWELL_MS)) {
            if (!xQueueReceive(packets, &p, pdMS_TO_TICKS(20))) continue;
            size_t i = 0;
            while (i < n && memcmp(&seen[i].from, &p.from, sizeof p.from)) ++i;
            if (i == PLACES) continue;
            if (i == n) seen[n++] = (place_t){ .from = p.from, .channel = channels[c] };
            if (++seen[i].packets > best.packets) best = seen[i];
        }
    }
    return best;
}

/* AP 1, AP 2 and so on, in the order in which it follows them. Public maps say where each access point stands, so its address stays on
 * the board. One that comes back after PLACES others gets a new number. */
static unsigned number_of(const uint8_t *mac)
{
    static struct { uint8_t mac[6]; unsigned number; } known[PLACES];
    static unsigned last;
    for (size_t i = 0; i < PLACES; ++i)
        if (known[i].number && !memcmp(known[i].mac, mac, sizeof known[i].mac)) return known[i].number;
    const size_t oldest = last % PLACES;
    memcpy(known[oldest].mac, mac, sizeof known[oldest].mac);
    return known[oldest].number = ++last;
}

/* Until the sender goes silent. */
static void follow(const sender_t *from)
{
    static char line[RF_SENSE_LINE_MAX];
    packet_t p;
    uint32_t before = 0u;
    TickType_t heard = xTaskGetTickCount();
    (void)rf_sense_init(&sensor, RF_SENSE_CSI, SUBCARRIERS, 20u);
    while (xTaskGetTickCount() - heard < pdMS_TO_TICKS(SILENT_MS)) {
        if (!xQueueReceive(packets, &p, pdMS_TO_TICKS(100)) || memcmp(&p.from, from, sizeof p.from)) continue;
        heard = xTaskGetTickCount();
        /* Packets that were sent together have the same time stamp. For them it is 1, because 0 stands for a period of 50 ms. */
        const int32_t passed = (int32_t)(p.at_us - before);
        const uint32_t dt_us = !before ? 0u : passed > 0 ? (uint32_t)passed : 1u;
        before = p.at_us;
        if (!rf_sense_push_csi_i8(&sensor, p.iq, dt_us)) continue;
        (void)rf_sense_line(&sensor, "csi-" CONFIG_IDF_TARGET, line);
        fputs(line, stdout);
        fflush(stdout);
    }
}

void app_main(void)
{
    packets = xQueueCreate(64, sizeof(packet_t));
    ESP_ERROR_CHECK(packets ? ESP_OK : ESP_ERR_NO_MEM);
    listen_only();
    for (;;) {
        const place_t place = survey();
        if (!place.packets) {
            puts("No access point here sends packets with OFDM. README.md says what helps");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        const unsigned number = number_of(place.from.mac);
        printf("Following AP %u on channel %u, %u packets per second\n", number, (unsigned)place.channel,
               (unsigned)(place.packets * 1000u / DWELL_MS));
        ESP_ERROR_CHECK(esp_wifi_set_channel(place.channel, WIFI_SECOND_CHAN_NONE));
        follow(&place.from);
        printf("AP %u went silent\n", number);
    }
}
