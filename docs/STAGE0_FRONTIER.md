# Stage 0: what can a capture prove?

Reviewed 2026-12-30 UTC. These are project descriptions, not measurements on a common bench. A sampler can fill a short buffer much faster than it can send that buffer to a computer. Compare channel width, memory, trigger, depth and transport together.

## Finite capture

* [ok-home/logic_analyzer](https://github.com/ok-home/logic_analyzer) (MIT) is an ESP-IDF component for inspecting a running program. Its S3 LCD_CAM table lists 8 channels at 80 MHz with 140,000 samples or 16 at 40 MHz with 70,000 in internal memory. With PSRAM8 it lists 8 at 10 MHz with 8,000,000 samples or 16 at 5 MHz with 4,000,000. Available memory limits depth. The author warns about SPI bus load and possible artifacts. The same table lists classic ESP32 I2S at 16 channels, 40 MHz, 50,000 samples and C3 GPSPI2 at 4 channels, 80 MHz, 60,000 samples. The README does not specify wire drop counters or an end record that proves completion. That is not evidence that the device silently drops data.
* [lmcapacho/ESP32_LogicAnalyzer](https://github.com/lmcapacho/ESP32_LogicAnalyzer) (GPL-3.0) lists 16 channels, up to 20 MHz and 64,000 samples for classic ESP32 (I2S DMA) and experimental S3 DevKitC-1 (LCD_CAM and GDMA). The reported S3 test at 20 MHz used a CH0 level trigger and 10,000 samples. Longer runs, multichannel triggers and RLE at that rate are not established. Its SUMP interface serves PulseView, not continuous USB capture. The README describes abandoning stalled DMA rather than inventing samples. Its README documents Arduino-ESP32 3.3.12 for classic; `platformio.ini` explicitly sets `framework = arduino` in `[env:esp32s3]`. WROOVER at 2 million samples and up to 2 MHz is under development.
* [gusmanb/logicanalyzer](https://github.com/gusmanb/logicanalyzer) (GPL-3.0) uses Raspberry Pi Pico hardware and PIO, not ESP32 peripherals. Its original RP2040 description gives 24 channels at 100 MS/s with about 32k samples. The buffer update lists maxima of 131,071, 65,535 and 32,767 samples at 8, 16 and 24 channels respectively. The Pico 2 (RP2350) development notes discuss 400 MS/s blast sampling and observed phase skew. They do not establish that rate with the original full depth and width. The projected 380k depth is not a measured result here.

## Other ways to work close to the chip

[ESP-DSP](https://github.com/espressif/esp-dsp) (Apache-2.0) documents ESP-IDF component integration. Its [benchmarks](https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html) include optimized S3 assembly and ANSI results for operations such as dot products. S3 PIE provides SIMD operations including multiply and accumulate. An assembly result alone does not identify the instructions used. [esp-hal](https://github.com/esp-rs/esp-hal) (MIT OR Apache-2.0) already supports bare-metal Rust without `std`. Bare metal and SIMD are established techniques. The narrower question here is what a freestanding C99 and assembly image can measure through raw hardware access, RAM download and a host verifier for WHO1 and EBM1.

## Why length alone is not enough

On 2026-10-08, [esp32-camera issue 867](https://github.com/espressif/esp32-camera/issues/867) opened as “PSRAM DMA mode + non-JPEG format (RGB565): frames that lost bytes are delivered as complete (`len` is forced to `recv_size`, no validation)”. The reporter saw damaged frames with nominal lengths. PSRAM bandwidth contention was a proposed cause. The closing discussion describes a fix for the reproduced early stop with empty trailing descriptors. Related [775](https://github.com/espressif/esp32-camera/issues/775) and [853](https://github.com/espressif/esp32-camera/issues/853) concern JPEG, including an end marker search window in 853. These are not measurements of a logic analyzer.

For EBM1, reject a missing or invalid final record, false `finalized_ok`, nonzero `dropped_frames`, mismatched counts or failed CRC-32C. Even a valid checksum can cover an already damaged buffer. Report the last completed GDMA descriptor, actual bytes and stop reason separately from wire delivery. If the chain runs out, report a finite capture limit, not sustained throughput. Detecting earlier sample loss requires independent evidence such as a known input sequence.

## Where these measurements fit

[tum-itsec/timestamps-unchained](https://github.com/tum-itsec/timestamps-unchained) is related work on Espressif bare-metal access and Wi-Fi hardware timestamps. Our timing references are host request intervals and USB frames, not Wi-Fi packet timestamps.

For S3 we measured 20 MHz on eight lanes for 4,194,304 one-byte samples with an SRAM ring and a CPU copy to OPI PSRAM. The 10 MHz, 8,000,000-sample PSRAM8 entry above has a different depth and setup. Neither rate alone establishes a speed advantage. Our [failed USB export](BENCH_RESULTS.md#historical-s3-direct-edma-sdk-diagnostic-case-00-four-board-usb--scaffolds) is a concrete example of a valid end record after missing data. These are engineering measurements, not priority claims.

## Radio and sampling references

A packet, a channel estimate and a stream of antenna samples answer different questions. If you want to measure a filter skirt, start with samples. If you want to measure how a room changes a Wi-Fi channel, CSI might save you a lot of work.

| Starting point | What to credit | What to check before choosing it |
|---|---|---|
| [esp-sdr](https://github.com/ESPARGOS/esp-sdr/tree/3ab3b65b) | Raw I/Q reception across the family | GPL distribution and PHY startup are separate considerations from access to samples. |
| [ESP32-CSI](https://github.com/StevenMHernandez/ESP32-CSI-Tool) and [Espressif CSI](https://github.com/espressif/esp-csi) | Collecting channel estimates from Wi-Fi packets | Estimates per subcarrier are not continuous ADC samples. |
| [esp32-ble-raw](https://github.com/search?q=esp32-ble-raw&type=repositories) | Raw BLE packet work is the relevant comparison | Check whether the specific fork exposes packets or actual modulator samples. Repository identity unresolved. |
| [Chalandi/Baremetal_esp32s3_nosdk](https://github.com/Chalandi/Baremetal_esp32s3_nosdk) | S3 startup without an SDK | Booting Xtensa does not establish RISC-V modem bring-up. |
| [esp-idf](https://github.com/espressif/esp-idf/tree/v5.3/components) | Continuous ADC, DMA, USB drivers and packet radio APIs | Check esp_phy dependencies separately from driver source licenses. |
| [esp-hal](https://github.com/esp-rs/esp-hal) | Rust bare-metal peripheral access across both CPU families, including DMA | Distinguish peripheral support from the radio firmware dependencies of a particular build. |
| [eSpDR](https://github.com/h0m3us3r/eSpDR/tree/f279bf82) | S3 playback engine and receive ring | Check reuse terms at the revision you use. Engine completion alone does not prove RF output. |
| [simantic-dev/esp-open-radio](https://github.com/simantic-dev/esp-open-radio) | Commit `21dbca76` (MIT + NOTICE): ESP-IDF v5.4 BLE link-layer controller on C3/S3/C5/C6/S31 using proprietary `libphy` | Open PHY, Wi-Fi and classic ESP32 are explicitly not planned; still relies on vendor `libphy`. |
| [espressif/esptool-js](https://github.com/espressif/esptool-js) and [esphome/esp-web-tools](https://github.com/esphome/esp-web-tools) | Browser Web Serial flashing for ESP chips | Established browser flashers; our static `web/` loader adds offline EBM1 decoding and zero external fetches (tested from Chrome on a classic ESP32, an ESP32-S3, an ESP32-C3 and an ESP32-C5). |
| [espressif/esp-claw](https://github.com/espressif/esp-claw) | Commit `497c316a` (read 2026-12-30, not run here): autonomous on-device AI agent and separate network MCP app over ESP-IDF, Rust, and Lua (S3, P4, C5, S31; `8 MB` flash + `8 MB` PSRAM) | Runs standalone over Wi-Fi with scripting, chat, display, and automation; our host-tethered USB `mcp_rpc` is narrower (7 fixed tools, requires host computer) but fits in `<= 20.5 KiB` flash or RAM-only with zero PSRAM and zero credentials on silicon. |

The gap to investigate is the combination: a permissively licensed, blob-free cold start on both S3 and C6, reproducible oscillator edge measurements, plus a separate SAR ADC to DMA path with measured drops under USB backpressure. Compare S3 USB OTG endpoints with C6 fixed USB Serial/JTAG, not as interchangeable USB controllers. We have not established that nobody ships this combination.
