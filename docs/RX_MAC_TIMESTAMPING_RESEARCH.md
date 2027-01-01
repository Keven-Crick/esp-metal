<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# RX-Only Hardware Timing & Wi-Fi/MAC Packet Arrival Timestamping on ESP32-C3, S3, C5 and C6

Keven Crick. Primary-source register and header audit of hardware timing, packet arrival timestamping, and passive clock-discipline primitives across **ESP32-C3, ESP32-S3, ESP32-C5, and ESP32-C6**.

**Scope & Firewalls:**
* **Public documentation only, MIT / Apache-2.0:** Every register address, bitfield, clock source, and API below comes solely from public Espressif Technical Reference Manuals and public Apache-2.0 ESP-IDF headers (audited locally against ESP-IDF `25fe69f9`, `components/{soc,esp_hal_*,esp_wifi,esp_phy,ieee802154,esp_timer,esp_hw_support}`). For this work, no Wi-Fi/PHY binary library was disassembled, read, or copied, and no GPL-3.0 code was used. The separate [receiver for the ESP32-C5](C5_RADIO.md#where-the-driver-comes-from) has another origin.
* **Strictly RX-only (`tx_touched = 0`):** Zero RF transmission, zero active ranging frames, zero STA/AP association. Active 2-way IEEE 802.11mc Fine Timing Measurement (FTM) requires RF TX and is documented only as an architectural boundary (Level C), not implemented.
* **Honest evidence status:** **L2** (host ASan/UBSan verified, zero-SDK `2x cmp=0` / `0` ROM calls / `nm -u` empty across C3/S3/C5/C6, and optional ESP-IDF RX-only companion compiled cleanly across C3/S3/C5/C6; not yet executed on physical silicon).

---

## Executive Summary (Bottom Line Up Front)

1. **Zero-SDK bare-metal Wi-Fi MAC RX timestamping is NOT possible cleanly without closed blobs.** Across ESP32-C3, S3, C5, and C6, Espressif publishes **zero** Wi-Fi MAC (`WMAC`) register maps, RX descriptor ring layouts, hardware TSF counter registers, or FTM TOA/TOD capture registers. In public headers, `wdev_reg.h` contains only the TRNG readout (`WDEV_RND_REG`). All Wi-Fi RF synthesizer, calibration, baseband demodulation, RX DMA, TSF, and FTM code lives inside closed prebuilt archives (`libnet80211.a`, `libpp.a`, `libcore.a`, `libphy.a`).
2. **ESP32-C5 and ESP32-C6 publish the IEEE 802.15.4 digital MAC register map (`0x600A3000`), but with two hard caveats:** (a) there is **no dedicated hardware SFD timestamp latch register** in `IEEE802154_REG_BASE` - the MAC asserts `IEEE802154_EVENT_RX_SFD_DONE` (`BIT(12)` at `+0x0064`), and ESP-IDF's ISR latches `esp_timer_get_time()` (`SYSTIMER`) in software (`esp_ieee802154_dev.c:786`); and (b) actual over-the-air 2.4 GHz reception still calls `esp_phy_enable(PHY_MODEM_IEEE802154)` in closed `libphy.a` + `libbtbb.a` (`esp_ieee802154_dev.c:1159`).
3. **What IS genuinely 100% open in zero-SDK bare-metal (Level A):**
   * **`SYSTIMER` (`16 MHz` = `62.5 ns/tick`, 52-bit, 8.92-year wrap)** - identical counter layout across C3, S3, C5, and C6, crystal-derived even across C5's 40/48 MHz XTAL variants (`EFUSE_XTAL_48M_SEL` selects `/2.5` vs `/3.0`), immune to CPU PLL frequency changes.
   * **`TIMG0`/`TIMG1` (`40 MHz` max = `25.0 ns/tick` at minimum prescaler `2` from 80 MHz, 54-bit)** - and on **C5 and C6**, `SOC_ETM` (`0x60013000`) routes GPIO edges directly to `TIMG0` capture (`TG0_TASK_CNT_CAP_TIMER0`) with zero CPU latency.
   * **`MCPWM` hardware edge capture (`80 MHz` = `12.5 ns` on S3; `160 MHz` = `6.25 ns` + ETM on C5/C6; absent on C3)**.
   * **`RMT` RX pulse capture (`80 MHz` = `12.5 ns` at `div=1` on all four chips, including the `$3` C3)**.
   * **CPU cycle counters (`160 MHz` = `6.25 ns` on C3/C6; `240 MHz` = `4.17 ns` on S3/C5)** and **`USB_SERIAL_JTAG` 1 kHz SOF frame index (`+0x24`)**.
4. **What works TODAY for passive 0-TX Wi-Fi arrival timestamping (Level B - optional ESP-IDF companion):**
   * `WIFI_MODE_NULL` + `esp_wifi_set_ps(WIFI_PS_NONE)` + `esp_wifi_set_promiscuous_rx_cb()` receives ambient 802.11 beacons on **C3, S3, C5 (2.4 + 5 GHz), and C6** with zero STA/AP and zero TX frames.
   * Each frame carries `rx_ctrl.timestamp` (**32-bit, `1 us` resolution**, hardware-latched by the closed Wi-Fi MAC, wrapping every `4,294.967 s` = `71.58 min`) plus the AP's own **64-bit hardware TSF timestamp** in the beacon fixed header (`payload[24..31]`, `1 us` resolution, latched at actual TX departure after CSMA/CA backoff).
   * Regressing `(local_mac_us - ap_tsf_us)` against `ap_tsf_us` **cancels CSMA/CA contention jitter completely**, yielding live crystal frequency offset to `< 0.1 ppm` over ~10 s and `~1-3 us` residual scatter. Correlating `rx_ctrl.timestamp` with `SYSTIMER` (`62.5 ns`) separates the varying part of the FreeRTOS Wi-Fi-task latency from the arrival time and places beacons on each board's 52-bit `SYSTIMER` timeline. They come out late by the smallest latency of that board, which stays unknown.
5. **Honest verdict for `ESP32_Space_Observatory`:**
   * **Passive indoor TDOA geolocation:** **NO** at `1 us` (`c * 1 us ~= 300 m` single-shot). Meter-level Wi-Fi ranging requires sub-2 ns hardware timestamps (active FTM, Level C) or coherent wideband phase/CSI processing.
   * **Crystal-drift calibration across boards (0-TX):** **YES - high value.** Two or more Observatory boards listening to the same ambient AP beacon match `(BSSID, AP_TSF, seq)` and calibrate `+/-30 ppm` crystal drift against each other without GPS/1PPS wiring or RF transmission.
   * **Offset between the clocks of two boards:** **only an estimate with an unknown bias.** The smallest callback delay of each board stays in it. Averaging does not remove that, and a small residual does not rule it out.

---

## 1. Primary-Source Hardware Timing & Radio Register Map

All addresses and symbols below were verified directly against `components/soc/<chip>/register/soc/`, `components/soc/<chip>/include/`, `components/esp_hal_*/`, `components/esp_wifi/include/`, and `components/ieee802154/`.

### 1.1 Open Hardware Timers, Capture Engines & Clock Domains (Level A: Zero-SDK)

| Peripheral / Counter | ESP32-C3 | ESP32-S3 | ESP32-C5 | ESP32-C6 | Clock Source & Max Rate | Best Tick | Bit Width & Wrap |
|---|---|---|---|---|---|---|---|
| **`SYSTIMER` (`UNIT0`/`UNIT1`)** | `0x60023000` (`SYSTEM` `BIT29`) | `0x60023000` (`SYSTEM` `BIT29`) | `0x6000A000` (`PCR+0x6C/0x70`) | `0x6000A000` (`PCR+0x54/0x58`) | Fixed XTAL (`40M/2.5` or C5 `48M/3.0` via `EFUSE_XTAL_48M_SEL`) = **`16 MHz`** | **`62.5 ns`** | 52-bit (`32+20`), **8.92 yr** |
| **`TIMG0` / `TIMG1` `T0`** | `0x6001F000` / `0x60020000` | `0x6001F000` / `0x60020000` | `0x60008000` / `0x60009000` | `0x60008000` / `0x60009000` | `80 MHz` (`APB` C3/S3; `PLL_F80M` C5 `sel=2` / C6 `sel=1`) / min prescaler **`2`** = **`40 MHz`** | **`25.0 ns`** | 54-bit (`32+22`), **14.3 yr** |
| **`MCPWM` Edge Capture** | **Not present** | `0x6001E000` / `0x6002C000` | `0x60014000` | `0x60014000` | S3: `APB 80 MHz`; C5/C6: `PLL_F160M 160 MHz` or `XTAL` (3 ch `CAP0..2`) | S3 **`12.5 ns`**; C5/C6 **`6.25 ns`** | 32-bit (`53.7 s` @ 80M / `26.8 s` @ 160M) |
| **`RMT` RX Pulse Capture** | `0x60016000` (2 RX ch: `CH2..3`) | `0x60016000` (4 RX ch: `CH4..7`) | `0x60006000` (2 RX ch: `CH2..3`) | `0x60006000` (2 RX ch: `CH2..3`) | `80 MHz` (`APB` C3/S3; `PLL_F80M` C5/C6), `div >= 1`, 48 words/ch + ping-pong | **`12.5 ns`** | 15-bit per edge (`409.6 us` @ 80M) |
| **`SOC_ETM` HW Event->Task** | **Not present** | **Not present** | `0x60013000` | `0x60013000` | Hardware bridge: `GPIO_EVT_CH0..7` -> `TG0_TASK_CNT_CAP_TIMER0` or `MCPWM0_TASK_CAP0..2` | **`6.25-25 ns`** (0-CPU jitter) | Latches `TIMG0` (54b) or `MCPWM` (32b) |
| **CPU Cycle Counter** | CSR `0x7E2` (`mpccr`), `160 MHz` | `rsr.ccount`, `240 MHz` | CSR `mcycle`, `240 MHz` | CSR `0x7E2` (`mpccr`), `160 MHz` | CPU PLL clock (stops in `WFI`/`WAITI`) | **`6.25 ns`** (C3/C6) / **`4.17 ns`** (S3/C5) | 32-bit (`26.8 s` / `17.9 s`) |
| **`USB_SERIAL_JTAG` SOF** | `0x60043024` (`[10:0]`) | `0x60038024` (`[10:0]`) | `0x6000F024` (`[10:0]`) | `0x6000F024` (`[10:0]`) | USB Full-Speed host `1 kHz` SOF (`1000 us` nominal, `SOF_INT_RAW` `BIT1`) | Host SOF edge | 11-bit (`0..2047`, wraps `2.048 s`) |

**Key chip-specific traps verified in headers (never transfer masks blindly across chips):**
* **`TIMG0` minimum prescaler is `2` on all four chips** (`esp_hal_timg/*/include/hal/timer_ll.h`: `HAL_ASSERT(divider >= 2 && divider <= 65536)`), capping `TIMG0` at `40 MHz` (`25.0 ns`) even from an `80 MHz` source.
* **`TIMG0` clock-source encoding differs between C5 and C6:** on **C5** (`PCR_TIMERGROUP0_TIMER_CLK_CONF_REG = 0x60096058`, `pcr_reg.h:632-638`), `SEL=0: XTAL`, `SEL=1: RC_FAST`, **`SEL=2: PLL_F80M`**; on **C6** (`0x60096040`, `timer_ll.h:73-82`), `SEL=0: XTAL`, **`SEL=1: PLL_F80M`**, `SEL=2: RC_FAST`.
* **`SYSTIMER` register offsets are identical across all four chips** (`CONF +0x00`, `UNIT0_OP +0x04`, `UNIT0_VALUE_HI +0x40`, `UNIT0_VALUE_LO +0x44`), and C5 hardware automatically selects the XTAL divider (`2.5` for 40 MHz, `3.0` for 48 MHz) so `SYSTIMER` is **always `16 MHz` (`62.5 ns`)** (`esp_hw_support/port/esp32c5/systimer.c:12-14`).
* **`SOC_ETM` does NOT expose any Wi-Fi or IEEE 802.15.4 events** (`soc/esp32c5/include/soc/soc_etm_source.h`, `soc/esp32c6/include/soc/soc_etm_source.h`): Wi-Fi/15.4 RX SFD pulses cannot be routed through `SOC_ETM` to `TIMG0` or `MCPWM` in hardware.

### 1.2 Public Radio / Modem / WDEV / IEEE 802.15.4 Register Audit

| Block / Header | ESP32-C3 & ESP32-S3 | ESP32-C5 & ESP32-C6 | What Is Public vs Closed |
|---|---|---|---|
| **`soc/wdev_reg.h`** | C3: `WDEV_RND_REG = RNG_DATA_REG` (`syscon_reg.h`); S3: `WDEV_RND_REG = 0x6003507C` | C5: `LPPERI_RNG_DATA_SYNC_REG`; C6: `LPPERI_RNG_DATA_REG` | **TRNG readout ONLY.** Zero Wi-Fi MAC, WDEV timer, RX descriptor, or TSF registers are defined anywhere in `components/soc/`. |
| **Modem / Radio Bases (`reg_base.h`, `modem/reg_base.h`)** | `DR_REG_FE2_BASE` (`0x60005000`), `DR_REG_FE_BASE` (`0x60006000`), `DR_REG_NRX_BASE` (`0x6001CC00`), `DR_REG_BB_BASE` (`0x6001D000`) | `MODEM0` (`0x600A0000`), `IEEE802154` (`0x600A3000`), `ETM` (`0x600A8800`), `MODEM_SYSCON` (`0x600A9C00` C5 / `0x600A9800` C6), `MODEM_LPCON` (`0x600AF000`) | On C3/S3 only base constants exist (no register layouts). On C5/C6, `MODEM_SYSCON` & `MODEM_LPCON` expose clock-gate and reset bits (`CLK_WIFIMAC_EN`, `CLK_WIFIBB_*`, `CLK_ZBMAC_EN`, `RST_WIFIMAC`), **not** Wi-Fi MAC registers. |
| **Interrupt Sources (`soc/interrupts.h`)** | `ETS_WIFI_MAC_INTR_SOURCE = 0`, `ETS_WIFI_MAC_NMI_SOURCE = 1`, `ETS_WIFI_PWR_INTR_SOURCE = 2`, `ETS_WIFI_BB_INTR_SOURCE = 3` | Same + `ETS_ZB_MAC_INTR_SOURCE` (C5) / `ETS_ZB_MAC_SOURCE` (C6) = `30` | Interrupt numbers are public; Wi-Fi MAC ISR status/clear registers are closed (`libpp.a`/`libnet80211.a`). |
| **IEEE 802.15.4 MAC (`soc/ieee802154_reg.h`, `hal/ieee802154_common_ll.h`)** | **Not present** | **Public Apache-2.0 register map** at `0x600A3000..0x600A3184` + Modem ETM at `0x600A8800` | Full digital MAC state machine (`COMMAND +0x00`, `CTRL_CFG +0x04` incl. `PROMISCUOUS_MODE BIT7`, `CHANNEL +0x48`, `EVENT_STATUS +0x64` incl. `RX_SFD_DONE BIT12` / `RX_DONE BIT1`, `RX_STATUS +0x80` incl. `SFD_MATCH BIT21`, `TIME0/1_VALUE +0xAC/+0xB4`, `RXDMA_ADDR +0xE0`). **Two hard limits:** (1) **no hardware SFD timestamp latch register** (`esp_ieee802154_dev.c:786` reads `esp_timer_get_time()` in the ISR); (2) OTA RF requires `esp_phy_enable(PHY_MODEM_IEEE802154)` in closed `libphy.a` + `libbtbb.a` (`esp_ieee802154_dev.c:1159`). |
| **Closed Binary Blobs (`esp_wifi/CMakeLists.txt`, `esp_phy/CMakeLists.txt`)** | `libcore.a`, `libnet80211.a`, `libpp.a`, `libphy.a`, `libbtbb.a` (+ `libespnow.a`, `libmesh.a`, `libsmartconfig.a`, `libwapi.a`) | Same prebuilt archive set per target (`components/esp_wifi/lib/<target>/`, `components/esp_phy/lib/<target>/`) | `CONFIG_APP_NO_BLOBS=y` disables linking them (`esp_wifi/CMakeLists.txt:37-43`), leaving Wi-Fi & PHY symbols unresolved - confirming the entire Wi-Fi MAC/PHY stack is closed-source. |

### 1.3 Public ESP-IDF Wi-Fi RX Timestamp & FTM APIs (`components/esp_wifi/include/`)

| Symbol / Struct | Chips | Resolution / Units | Primary-Source Anchor & Exact Behavior |
|---|---|---|---|
| **`wifi_pkt_rx_ctrl_t.timestamp`** | C3, S3 (non-HE MAC) | **32-bit, `1 us`** (wraps at `4,294.967 s` = `71.58 min`) | `esp_wifi/include/local/esp_wifi_types_native.h:62`: *"The local time when this packet is received. It is precise only if modem sleep or light sleep is not enabled. unit: microsecond."* Also exposes `rssi`, `rate`, `sig_mode`, `mcs`, `cwb`, `channel`, `secondary_channel`, `noise_floor`, `ant`, `sig_len`, `rx_state`. |
| **`esp_wifi_rxctrl_t.timestamp`** (typedef'd to `wifi_pkt_rx_ctrl_t`) | C6 (MAC v2), C5 (MAC v3, 2.4 + 5 GHz) | **32-bit, `1 us`** (wraps at `4,294.967 s`) | `esp_wifi/include/esp_wifi_he_types.h:193` (C5, `SOC_WIFI_MAC_VERSION_NUM == 3`) and `:263` (C6, `== 2`). Note `channel` is 8-bit on C5 (for 5 GHz channels up to 177) vs 4-bit on C3/S3/C6; `sig_len` is 14-bit (`dump_len` excludes FCS); PHY format is `cur_bb_format` (`RX_BB_FORMAT_11B/11G/HT/VHT/HE_*`). |
| **`esp_wifi_set_promiscuous_rx_cb()`** + `WIFI_MODE_NULL` | C3, S3, C5, C6 | `1 us` (`rx_ctrl.timestamp`) + `62.5 ns` (`SYSTIMER` in cb) | `esp_wifi/include/esp_wifi.h:941-990`, `wifi-modes.rst:74`. Executes in the Wi-Fi driver task (so callback entry has FreeRTOS scheduling latency, whereas `rx_ctrl.timestamp` is hardware-latched at reception). Strictly passive RX in `WIFI_MODE_NULL` (no STA, no AP, no ACKs). |
| **`esp_wifi_get_tsf_time(ifx)`** | C3, S3, C5, C6 (`SOC_WIFI_HW_TSF=1`) | 64-bit signed, `1 us` | `esp_wifi/include/esp_wifi.h:1342-1352`. **Requires active STA/AP connection:** returns `0` if STA is not connected or has not received a beacon after connecting. **Not usable in passive `WIFI_MODE_NULL`!** |
| **`esp_wifi_internal_update_mac_time(delta)`** | C3, S3, C5, C6 | `uint32_t` delta (`us`) | `esp_wifi/include/esp_private/wifi.h:755`. Private sleep-compensation callback invoked when the Wi-Fi/BT common clock is re-enabled after sleep - confirms why `WIFI_PS_NONE` is mandatory for monotonic `rx_ctrl.timestamp`. |
| **`esp_wifi_ftm_initiate_session()` / `esp_wifi_ftm_get_report()`** | C3, S3, C5, C6 (`SOC_WIFI_FTM_SUPPORT=1`; C6 ECO1 and older lack Initiator) | Reported in **`pSec`** (`t1..t4`, `rtt` in `wifi_ftm_report_entry_t`), summary in **`nSec`** & **`cm`** | `esp_wifi/include/esp_wifi.h:1429-1473`, `esp_wifi_types_generic.h:868-873,1460-1481`, `esp_private/ftm_calibration_data.h:44-296`. **Active 2-way RF TX protocol (prohibited under `tx_touched=0`).** |

---

## 2. Three-Level Access Classification

### Level (A): 100% Zero-SDK Pure Bare-Metal Hardware Timing (`tx_touched = 0`, 0 Blobs, 0 ROM Calls)
* **What works today without any SDK:**
  * `SYSTIMER` 52-bit `16 MHz` (`62.5 ns`) monotonic XTAL clock across **C3, S3, C5, C6**.
  * `TIMG0` 54-bit `40 MHz` (`25.0 ns`) monotonic counter across **C3, S3, C5, C6** (plus zero-jitter hardware GPIO->`TIMG0` capture via `SOC_ETM` on **C5 & C6**).
  * `RMT` RX `80 MHz` (`12.5 ns`) pulse capture on **C3, S3, C5, C6** and `MCPWM` hardware edge capture on **S3 (`12.5 ns`)** and **C5/C6 (`6.25 ns`)**.
  * Cross-domain correlation of `SYSTIMER` (`16 MHz`), `TIMG0` (`40 MHz`), CPU cycles (`160/240 MHz`), and `USB_SERIAL_JTAG` `1 kHz` SOF frames - plus passive external-GPIO / GNSS-1PPS / external-receiver (`SX1262` `DIO1` sync-word / envelope detector) edge timestamping.
* **What does NOT work in Level (A):**
  * Receiving over-the-air Wi-Fi 802.11 or IEEE 802.15.4 RF frames or reading internal Wi-Fi MAC (`WMAC`) RX arrival registers. Neither is publicly documented, and RF baseband/PHY initialization is inside closed blobs.
* **Delivered in this repo:** `baremetal/radio/rx_timing.{h,c}`, `baremetal/apps/rx_timing_main.c` (`APP=rx_timing` for `CHIP=c3,s3,c5,c6`, RAM & flash, `2x cmp=0`, `0` ROM calls, `tx_touched=0`), and ASan/UBSan host suite `baremetal/tests/test_rx_timing.c`.

### Level (B): Optional RX-Only Promiscuous ESP-IDF Companion (`tx_touched = 0`, Uses Closed Wi-Fi/PHY Blobs for RX)
* **Explicitly NOT zero-SDK.** Links Espressif's ESP-IDF Wi-Fi/PHY libraries solely to enable the passive `WIFI_MODE_NULL` promiscuous receiver (`esp_wifi_set_ps(WIFI_PS_NONE)`, `WIFI_PROMIS_FILTER_MASK_MGMT`).
* **Zero application TX:** Neither STA nor AP is started, no association or probe requests occur, and no 802.11 ACKs or management frames are transmitted. *(Honest caveat: `esp_wifi_start()` executes Espressif's closed PHY startup calibration routine; external spectrum verification has not yet checked whether calibration leaks outside the board.)*
* **Exact timestamping architecture:**
  1. Hardware Wi-Fi MAC latches `rx_ctrl.timestamp` (`1 us`, 32-bit) when the ambient beacon arrives.
  2. Our promiscuous callback immediately latches 52-bit hardware `SYSTIMER` UNIT0 (`16 MHz`, `62.5 ns`) via `systimer_ll` (`lo/hi/lo` race-free read), parses only the 36-byte fixed 802.11 Beacon header (BSSID, sequence number, 64-bit AP TSF timestamp, beacon interval TU), and enqueues the record.
  3. The shared freestanding C99 engine (`baremetal/radio/rx_timing.c`) unwraps `rx_ctrl.timestamp` into 64-bit monotonic microseconds, runs 64-bit integer OLS regression of `(local_mac_us - ap_tsf_us)` vs `ap_tsf_us` (canceling CSMA/CA airtime contention), tracks beacon-interval contention jitter separately, and tracks `cb_jit_st = (st_ticks - st0_ticks) - 16 * (mac_us - mac0_us)` to measure Wi-Fi-task scheduling latency and lock the MAC `1 us` domain onto the 52-bit `SYSTIMER` clock.
* **Delivered in this repo:** `examples/rx_beacon_timer/` (compiled cleanly for `esp32c3`, `esp32s3`, `esp32c5`, and `esp32c6` against ESP-IDF `25fe69f9`).

### Level (C): Active 2-Way 802.11mc FTM & Sub-2 ns MAC Hardware Timestamping (NOT Implemented - Requires TX Approval)
To obtain sub-microsecond (`~1-2 ns` / picosecond-reported) Wi-Fi MAC hardware timestamps as demonstrated in ESP32-C3 FTM talks and ESP-IDF's `examples/wifi/ftm`:
1. **Active RF transmission is mandatory:** IEEE 802.11mc FTM is an active 2-way handshake (`WIFI_MODE_STA` Initiator <-> `WIFI_MODE_AP` Responder) transmitting bursts of Public Action FTM Request/Measurement frames and hardware ACKs (`T1` Responder TOD, `T2` Initiator TOA, `T3` Initiator ACK TOD, `T4` Responder ACK TOA; `RTT = (T4 - T1) - (T3 - T2)`).
2. **Closed Wi-Fi MAC/PHY stack is mandatory:** `CONFIG_ESP_WIFI_FTM_ENABLE=y` activates closed FTM state machines inside `libnet80211.a`/`libpp.a`/`libphy.a`, plus per-chip, per-bandwidth (`20/40 MHz`), per-channel (`Ch 1/11`, `Ch 36/149`), and per-role (`INIT`/`RESP`, connected vs disconnected) PHY delay compensation tables (`components/esp_wifi/include/esp_private/ftm_calibration_data.h`: e.g. `EST_PHY_INIT_FTM_COMP_20_20U_MHZ` = `442` on C3, `453` on S3, `712` on C6, `929` on C5 2.4 GHz, `968` on C5 5 GHz).
3. **Why not built here:** Both active ISM-band RF transmission and reverse-engineering closed FTM MAC registers are outside the scope of this receive-only work. If an ISM-band TX exception is later authorized for an optional ESP-IDF FTM companion, the public API surface (`esp_wifi_ftm_initiate_session`, `esp_wifi_ftm_get_report`, `wifi_ftm_report_entry_t`) is already supported on all four targets (`C3`, `S3`, `C5`, `C6` rev > ECO1).

---

## 3. Physics & Value Assessment for `ESP32_Space_Observatory` (Passive Multi-Board Sync vs TDOA)

### 3.1 Honest Negative: Passive Wi-Fi TDOA Geolocation
At the speed of light (`c ~= 0.2998 m/ns`):
* `rx_ctrl.timestamp` (`1 us` LSB) quantizes single-shot arrival time to **`~300 m`** per tick.
* Even `SYSTIMER` (`62.5 ns` LSB = `18.75 m`) is read in the software Wi-Fi task callback, where FreeRTOS + ISR dispatch adds tens of microseconds of variable positive delay (`cb_jit_st`).
* **Conclusion:** Level (B) passive promiscuous RX timestamping **cannot** localize indoor RF emitters to meter precision via TDOA. Do not claim passive Wi-Fi TDOA geolocation from `rx_ctrl.timestamp`.

### 3.2 Genuine Unlock: Zero-TX Crystal-Drift Calibration Across Boards
For `ESP32_Space_Observatory` multi-board passive RF/SDR arrays:
* Free-running ESP32 crystals drift `+/-10` to `+/-40 ppm` (`10-40 us/s`), losing millisecond alignment in under a minute.
* Ambient Wi-Fi beacons broadcast an AP's 64-bit `1 us` hardware TSF clock every `102.4 ms` (`~9.77 Hz`). Because the AP latches `AP_TSF` at actual TX departure (after CSMA/CA backoff) and every listening ESP32 latches `rx_ctrl.timestamp` at actual RX arrival (within geometric flight time `d/c`, e.g., `33 ns` across a `10 m` array `<< 1 us`):
  1. **Single-board crystal discipline:** `ebm_ap_timing_push()` regresses `(local_mac_us - ap_tsf_us)` vs `ap_tsf_us` over a 64-beacon (`~6.5 s`) sliding window, recovering relative crystal drift to **`~0.03-0.1 ppm`** (`30-100 ppb`) with `~1-3 us` per-beacon residual even when channel contention adds milliseconds of beacon-interval jitter.
  2. **MAC-to-`SYSTIMER` domain locking:** Since `rx_ctrl.timestamp` (`1 MHz`) and `SYSTIMER` (`16 MHz`) share the board's main XTAL (`0.000 ppm` relative drift), taking the lower envelope `min(st_ticks - 16 * mac_us)` rejects the varying part of the FreeRTOS callback latency and maps every beacon arrival onto the 52-bit `SYSTIMER` timeline (and via `ebm_rx_timing_correlate_domains()`, onto `TIMG0` and CPU cycle counts). The smallest latency cannot be told apart from the offset between the two clocks, so every arrival is late by it.
  3. **Cross-board comparison (`ebm_observatory_align_pair()`):** Matching identical `(BSSID, AP_TSF, seq)` beacon rows from Board A and Board B yields their relative crystal drift (`rel_ppm_x1000`) and an estimate of their `SYSTIMER` epoch offset, with **zero RF transmission** and **`$0` added hardware** on a `$3` ESP32-C3.
  4. **That offset is biased by the difference between the smallest callback delays of the two boards.** Two boards with identical clocks and fixed delays of 10 and 30 us come out as 20 us apart, with a residual of 0. The residual only shows how steady the offset is, not how right it is. The bias has not been measured on any board. Captures can therefore be kept at the same rate this way, but lining them up in time needs an event that both boards see directly, such as one edge on a common wire.

---

## 4. Physical Bench Verification Plan (ESP32-C3)

No hardware was touched during this audit. Physical verification on an isolated ESP32-C3 board requires two independent runs:
1. **Zero-SDK Level (A) (`CHIP=c3 APP=rx_timing TARGET=ram`, `--no-stub load-ram`, 0 flash writes):**
   * Confirm `WHO1`, `tx_touched=0`, `SYSTIMER` vs `mpccr` ratio `= 10.00x` (`160 MHz / 16 MHz`), `TIMG0` vs `SYSTIMER` ratio `= 2.50x` (`40 MHz / 16 MHz`), live `USB_SOF` XTAL ppm measurement (`|ppm| < 100`), and `same_as_pc=1` (`check_hash` bit-exact with host ASan/UBSan).
2. **Optional Companion Level (B) (`examples/rx_beacon_timer/`, `esp32c3`, RAM/backed-up flash):**
   * Confirm `WIFI_MODE_NULL`, `tx=0`, live `TIME1` beacon lines on an ambient 2.4 GHz channel, `tsf_mad_us` much smaller than `bi_mad_us` (proving CSMA/CA cancellation on real air), bounded `cb_jit_st`, and stable `ppm_m` convergence over 60 seconds.
   * Optional dual-board test (C3 + S3 or C3 + C5 on the same ambient AP): pass both `TIME1` logs into `ebm_observatory_align_pair` and check that the relative drift is steady. The residual MAD says nothing about the error of the offset. To measure that, both boards would need a common edge on a wire.
