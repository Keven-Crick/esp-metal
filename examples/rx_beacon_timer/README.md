<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Passive Ambient Wi-Fi Beacon Timestamping & Crystal-Drift Tracker (`rx_beacon_timer`)

**Optional ESP-IDF RX-only companion, and NOT zero-SDK.** This example requires ESP-IDF (v5.x or v6.x) and links Espressif's closed Wi-Fi and PHY binary libraries (`libnet80211.a`, `libpp.a`, `libphy.a`) to receive over-the-air 802.11 Beacon frames. The zero-SDK images in [baremetal/](../../baremetal/README.md) have no Wi-Fi stack and cannot receive Wi-Fi frames; see [docs/RX_MAC_TIMESTAMPING_RESEARCH.md](../../docs/RX_MAC_TIMESTAMPING_RESEARCH.md) for the full register audit and three-level access boundary.

**Status: L2.** Built cleanly for `esp32c3`, `esp32s3`, `esp32c5`, and `esp32c6`. Not yet executed on physical silicon.

## Strictly RX-Only (`0-TX`, `WIFI_MODE_NULL`)

* Starts neither a Station (`STA`) nor a SoftAP (`AP`), associates with nothing, requires no credentials, and sends zero Wi-Fi frames or 802.11 ACKs.
* Calls `esp_wifi_set_ps(WIFI_PS_NONE)` so `rx_ctrl.timestamp` stays monotonic and uncorrupted by modem sleep.
* Parses only the 36-byte fixed 802.11 Beacon header (`Frame Control == 0x80`, BSSID, sequence number, 64-bit AP TSF timestamp, beacon interval TU). Never inspects SSIDs, vendor IEs, or user payloads.
* Prints no addresses, because public maps say where access points stand, and a log would give away where you are. In the output they are `ap=1`, `ap=2` and so on.
* **Honest caveat:** `esp_wifi_start()` runs Espressif's closed PHY startup calibration internally. External RF instrumentation has not yet verified whether calibration emits measurable energy outside the board.

## What It Measures

For up to 8 concurrent ambient access points on the busiest discovered channel (`2.4 GHz` on C3/S3/C6; `2.4 + 5 GHz` on C5), every Beacon passes through [baremetal/radio/rx_timing.c](../../baremetal/radio/rx_timing.c) - the exact same freestanding fixed-point C99 engine verified on host ASan/UBSan and in `APP=rx_timing` - emitting one machine-parseable `TIME1` line per beacon:

```text
TIME1 chip=esp32c3 ap=1 ch=6 seq=1234 rssi=-52 ap_tsf=... mac_us=... st52=... ppm_m=24997 tsf_mad=1 bi_mad=759 cb_jit_st=48 n=64 tx=0
```

| Field | Meaning |
|---|---|
| `ap` | Number of the access point, in the order in which they turned up on this board. It keeps its number when it comes back after a new survey. |
| `ap_tsf` | 64-bit Access Point hardware TSF timestamp (`1 us`), latched by the AP at actual TX departure (after CSMA/CA backoff). |
| `mac_us` | Unwrapped 64-bit local Wi-Fi MAC RX arrival time (`1 us`), derived from 32-bit `rx_ctrl.timestamp` (survives 71.58-minute rollovers). |
| `st52` | Local 52-bit hardware `SYSTIMER` UNIT0 tick count (`16 MHz` = `62.5 ns/tick`, 8.92-year wrap) latched at promiscuous callback entry. |
| `ppm_m` | Live 64-beacon sliding OLS crystal frequency offset `(f_local - f_ap) / f_ap` in **milli-ppm (`ppb`)** - CSMA/CA airtime jitter cancels out via `ap_tsf`. |
| `tsf_mad` | Mean absolute residual around the OLS line (`us`) - measures true hardware MAC/TSF timing noise floor. |
| `bi_mad` | Mean absolute deviation of inter-beacon intervals from `k * BI * 1024 us` (`us`) - measures CSMA/CA channel contention jitter separately. |
| `cb_jit_st` | Callback dispatch delay above the minimum `(st52 - 16*mac_us)` lower envelope, in `62.5 ns` `SYSTIMER` ticks - shows how much the FreeRTOS Wi-Fi-task latency varies. The minimum itself is unknown, and stays in every arrival time that is converted to `SYSTIMER` ticks. |
| `tx=0` | Passive RX-only invariant marker. |

## Comparing the Clocks of Several Boards for `ESP32_Space_Observatory`

Each board counts the access points for itself, so `ap` does not say which rows belong together. `ap_tsf` and `seq` do. Matching identical `(ap_tsf, seq)` rows captured by two or more Observatory boards (and passing their `SYSTIMER`-locked arrival ticks into `ebm_observatory_align_pair()` in `baremetal/radio/rx_timing.c`) recovers their relative crystal drift (`ppb`) with **zero RF transmission** and **no 1PPS cabling**. It also estimates the offset between their `SYSTIMER` epochs, but the smallest callback delay of each board stays in that estimate. The bias is unknown, averaging does not remove it, and a small residual does not rule it out. Note that `1 us` (`~300 m`) raw `rx_ctrl.timestamp` resolution is **not** sufficient for meter-scale passive indoor Wi-Fi TDOA localization.

## Build

In a shell with ESP-IDF's `export.sh` loaded (replace `esp32c3` with `esp32s3`, `esp32c5`, or `esp32c6`):

```bash
idf.py -C examples/rx_beacon_timer -B build/rx_beacon_esp32c3 set-target esp32c3 build
```

Flashing overwrites the board's flash. [Back up flash first](../../SKILL.md#backup-first):

```bash
idf.py -C examples/rx_beacon_timer -B build/rx_beacon_esp32c3 -p PORT flash monitor
```
