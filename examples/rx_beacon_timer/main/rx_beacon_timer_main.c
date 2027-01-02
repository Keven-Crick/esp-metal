/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Optional RX-only ESP-IDF companion, and NOT zero-SDK: Espressif's closed
 * Wi-Fi and PHY libraries receive ambient 802.11 Beacon frames in WIFI_MODE_NULL promiscuous
 * mode (zero STA, zero AP, zero TX frames).
 *
 * Every incoming Beacon is timestamped against both:
 *   1. rx_ctrl.timestamp (32-bit, 1 us, latched by the Wi-Fi MAC hardware on RX arrival), and
 *   2. SYSTIMER UNIT0 (52-bit, fixed 16 MHz = 62.5 ns/tick, latched in software at callback entry),
 * and passed into baremetal/radio/rx_timing.c - the same freestanding C99 engine checked by the
 * zero-SDK images and host ASan/UBSan suite - to compute live per-AP crystal ppm offset (using
 * the AP's 64-bit hardware TSF timestamp to cancel CSMA/CA contention), beacon-interval jitter,
 * and callback dispatch latency for passive multi-board time synchronization.
 *
 * Supported targets: esp32c3, esp32s3, esp32c5 (2.4 + 5 GHz), and esp32c6.
 * Evidence status: L2 (compiled cleanly for all four targets; not yet run on physical silicon). */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "soc/soc.h"
#include "soc/systimer_reg.h"
#include "rx_timing.h"

#define MAX_TRACKED_APS  8u
#define SURVEY_DWELL_MS  300u   /* ~3 beacons per AP at 100 TU (102.4 ms) */
#define SILENT_RESCAN_MS 10000u /* re-survey if channel goes quiet for 10 s */
#define QUEUE_DEPTH      64u
#define KNOWN_APS        32u    /* the last ones, which keep their number */

static const uint8_t s_channels[] = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
#if CONFIG_SOC_WIFI_SUPPORT_5G
    36, 40, 44, 48, 52, 56, 60, 64,
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
    149, 153, 157, 161, 165,
#endif
};

static QueueHandle_t s_beacon_q;
static ebm_ap_timing_t s_aps[MAX_TRACKED_APS];
static size_t s_ap_count;
static uint32_t s_dropped_q;

/* Race-free 52-bit hardware SYSTIMER UNIT0 snapshot (16 MHz = 62.5 ns/tick across C3/S3/C5/C6).
 * Matches systimer_hal_get_counter_value() LO/HI/LO loop so concurrent esp_timer reads cannot tear. */
static inline uint64_t read_systimer52_ticks(void)
{
    REG_WRITE(SYSTIMER_UNIT0_OP_REG, SYSTIMER_TIMER_UNIT0_UPDATE);
    while (!(REG_READ(SYSTIMER_UNIT0_OP_REG) & SYSTIMER_TIMER_UNIT0_VALUE_VALID)) {
    }
    uint32_t lo = REG_READ(SYSTIMER_UNIT0_VALUE_LO_REG);
    uint32_t hi = 0u;
    for (unsigned tries = 0u; tries < 8u; ++tries) {
        hi = REG_READ(SYSTIMER_UNIT0_VALUE_HI_REG) & 0x000fffffu;
        uint32_t lo2 = REG_READ(SYSTIMER_UNIT0_VALUE_LO_REG);
        if (lo2 == lo) break;
        lo = lo2;
    }
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

/* Executes in the Wi-Fi driver task: snapshot SYSTIMER immediately, inspect only the 36-byte
 * 802.11 Beacon fixed header (zero SSID/payload reads), and enqueue without blocking. */
static void beacon_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    const uint64_t st52 = read_systimer52_ticks();
    if (type != WIFI_PKT_MGMT || !buf) return;

    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.rx_state != 0) return;
    if (pkt->rx_ctrl.sig_len < 40u) return; /* 36-byte fixed Beacon header + 4-byte FCS */

    ebm_beacon_obs_t obs;
    memset(&obs, 0, sizeof(obs));
    if (!ebm_parse_wifi_beacon(pkt->payload, 36u, &obs.hdr)) return;

    obs.mac_ts32_us = (uint32_t)pkt->rx_ctrl.timestamp;
    obs.st52_ticks  = st52;
    obs.channel     = (uint8_t)pkt->rx_ctrl.channel;
    obs.rssi        = (int8_t)pkt->rx_ctrl.rssi;
    obs.noise_floor = (int8_t)pkt->rx_ctrl.noise_floor;
#if CONFIG_SOC_WIFI_HE_SUPPORT
    obs.phy_fmt     = (uint8_t)pkt->rx_ctrl.cur_bb_format;
#else
    obs.phy_fmt     = (uint8_t)pkt->rx_ctrl.sig_mode;
#endif
    obs.tx_touched  = 0u;

    if (xQueueSend(s_beacon_q, &obs, 0) != pdTRUE) {
        s_dropped_q += 1u;
    }
}

/* Passive RX-only Wi-Fi bring-up: WIFI_MODE_NULL (no STA, no AP, zero TX frames),
 * WIFI_PS_NONE so hardware MAC timestamps remain continuous and monotonic. */
static void start_passive_rx_only(void)
{
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    const wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT,
    };
    init.nvs_enable = 0;
    (void)nvs_flash_init(); /* Holds PHY calibration data only; zero Wi-Fi credentials saved. */
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(beacon_rx_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
}

/* Passive all-channel survey: picks the channel with the most received beacons (0-TX). */
static uint8_t survey_best_channel(uint32_t *best_beacons_out)
{
    uint8_t best_ch = 0u;
    uint32_t best_cnt = 0u;
    ebm_beacon_obs_t obs;

    for (size_t i = 0u; i < sizeof(s_channels); ++i) {
        if (esp_wifi_set_channel(s_channels[i], WIFI_SECOND_CHAN_NONE) != ESP_OK) continue;
        xQueueReset(s_beacon_q);
        uint32_t cnt = 0u;
        const TickType_t start = xTaskGetTickCount();
        while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(SURVEY_DWELL_MS)) {
            if (xQueueReceive(s_beacon_q, &obs, pdMS_TO_TICKS(20)) == pdTRUE) {
                cnt += 1u;
            }
        }
        if (cnt > best_cnt) {
            best_cnt = cnt;
            best_ch = s_channels[i];
        }
    }
    if (best_beacons_out) *best_beacons_out = best_cnt;
    return best_ch;
}

static ebm_ap_timing_t *find_or_alloc_ap(const uint8_t bssid[6])
{
    for (size_t i = 0u; i < s_ap_count; ++i) {
        if (memcmp(s_aps[i].bssid, bssid, 6u) == 0) return &s_aps[i];
    }
    if (s_ap_count >= MAX_TRACKED_APS) return NULL;
    ebm_ap_timing_t *slot = &s_aps[s_ap_count++];
    ebm_ap_timing_init(slot, bssid);
    return slot;
}

/* 1, 2 and so on, in the order in which they turn up. Public maps say where each access point stands, so its address stays
 * on the board. One that comes back after KNOWN_APS others gets a new number. */
static unsigned ap_number(const uint8_t bssid[6])
{
    static struct { uint8_t bssid[6]; unsigned number; } known[KNOWN_APS];
    static unsigned last;
    for (size_t i = 0u; i < KNOWN_APS; ++i) {
        if (known[i].number && memcmp(known[i].bssid, bssid, 6u) == 0) return known[i].number;
    }
    const size_t oldest = last % KNOWN_APS;
    memcpy(known[oldest].bssid, bssid, 6u);
    known[oldest].number = ++last;
    return last;
}

/* The line of the shared engine, with ap=1 where it has the address. */
static void print_line(const ebm_ap_timing_t *ap)
{
    static char line[EBM_TIMING_LINE_MAX];
    (void)ebm_timing_format_line(ap, CONFIG_IDF_TARGET, line);
    const char *at = strstr(line, " bssid="), *rest = at ? strchr(at + 1, ' ') : NULL;
    if (!rest) return;
    printf("%.*s ap=%u%s", (int)(at - line), line, ap_number(ap->bssid), rest);
    fflush(stdout);
}

static void track_channel(uint8_t ch)
{
    ebm_beacon_obs_t obs;

    s_ap_count = 0u;
    s_dropped_q = 0u;
    xQueueReset(s_beacon_q);
    ESP_ERROR_CHECK(esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE));

    TickType_t last_rx = xTaskGetTickCount();
    while ((xTaskGetTickCount() - last_rx) < pdMS_TO_TICKS(SILENT_RESCAN_MS)) {
        if (xQueueReceive(s_beacon_q, &obs, pdMS_TO_TICKS(100)) != pdTRUE) continue;
        last_rx = xTaskGetTickCount();
        ebm_ap_timing_t *ap = find_or_alloc_ap(obs.hdr.bssid);
        if (!ap) continue;
        if (!ebm_ap_timing_push(ap, &obs)) continue;
        print_line(ap);
    }
}

void app_main(void)
{
    ebm_rx_timing_check_t chk;
    const int chk_ok = ebm_rx_timing_self_check(&chk);
    printf("SELFCHECK target=%s ok=%d mask=0x%x hash=0x%08x same_as_pc=%d tx=0\n",
           CONFIG_IDF_TARGET, chk_ok, (unsigned)chk.passed_mask, (unsigned)chk.hash,
           (chk.hash == EBM_RX_TIMING_CHECK_HASH) ? 1 : 0);
    fflush(stdout);

    s_beacon_q = xQueueCreate(QUEUE_DEPTH, sizeof(ebm_beacon_obs_t));
    ESP_ERROR_CHECK(s_beacon_q ? ESP_OK : ESP_ERR_NO_MEM);
    start_passive_rx_only();

    for (;;) {
        uint32_t seen = 0u;
        const uint8_t ch = survey_best_channel(&seen);
        if (ch == 0u || seen == 0u) {
            puts("STATUS no ambient 802.11 beacons heard; retrying survey (tx=0)");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        printf("STATUS locked ch=%u survey_beacons=%lu tracking_max=%u mode=WIFI_MODE_NULL tx=0\n",
               (unsigned)ch, (unsigned long)seen, (unsigned)MAX_TRACKED_APS);
        fflush(stdout);
        track_channel(ch);
        printf("STATUS channel=%u quiet dropped_q=%lu rescanning (tx=0)\n",
               (unsigned)ch, (unsigned long)s_dropped_q);
        fflush(stdout);
    }
}
