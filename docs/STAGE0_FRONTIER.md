# Related projects, and what a capture can prove

Read on 2026-12-30. The figures are the projects' own, not measurements on a common bench.

## Logic analyzers

A chip can fill a short buffer much faster than it can send it to a computer. So compare channels, memory, trigger, depth and transport together.

| Project | What it lists |
|---|---|
| [ok-home/logic_analyzer](https://github.com/ok-home/logic_analyzer) (MIT), an ESP-IDF component for inspecting a running program | S3: 8 channels at 80 MHz with 140,000 samples, or 16 at 40 MHz with 70,000. With PSRAM: 8 at 10 MHz with 8,000,000, or 16 at 5 MHz with 4,000,000. Classic ESP32: 16 at 40 MHz with 50,000. C3: 4 at 80 MHz with 60,000. The author warns about SPI bus load and possible artifacts |
| [lmcapacho/ESP32_LogicAnalyzer](https://github.com/lmcapacho/ESP32_LogicAnalyzer) (GPL-3.0), for Arduino and PulseView | Classic ESP32: 16 channels, up to 20 MHz and 64,000 samples. S3: experimental, tested at 20 MHz with 10,000 samples |
| [gusmanb/logicanalyzer](https://github.com/gusmanb/logicanalyzer) (GPL-3.0), for the Raspberry Pi Pico | 24 channels at 100 MS/s. At most 131,071, 65,535 or 32,767 samples with 8, 16 or 24 channels |

[Our own capture](BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4) takes 8 channels at 40 MHz into PSRAM, up to 4 MiB at a time, and so far only from the chip's own timers.

## Why length alone is not enough

In [esp32-camera issue 867](https://github.com/espressif/esp32-camera/issues/867), frames that had lost bytes on the way into PSRAM were delivered as complete, with their nominal length. Our own [failed USB export](BENCH_RESULTS.md#historical-s3-direct-edma-sdk-diagnostic-case-00-four-board-usb--scaffolds) had a valid end record after missing data.

So for EBM1, reject a missing or invalid final record, false `finalized_ok`, nonzero `dropped_frames`, mismatched counts or a failed CRC-32C. Even then, a valid checksum can cover a buffer that was damaged before. Only a known input shows that. If the DMA chain runs out, report a finite capture, not a sustained rate.

## Bare metal, SIMD and radio

A packet, a channel estimate and a stream of antenna samples answer different questions. To measure a filter you need samples. To see how a room changes a Wi-Fi channel, channel estimates (CSI) are enough.

| Project | What to credit | What to check before choosing it |
|---|---|---|
| [esp-sdr](https://github.com/ESPARGOS/esp-sdr/tree/3ab3b65b) by ESPARGOS | Raw I/Q reception across the family, before this project | It is under the GPL |
| [esp-open-radio](https://github.com/simantic-dev/esp-open-radio) (MIT, with a NOTICE) | A BLE link layer for C3, S3, C5, C6 and S31, read at commit `21dbca76` | It relies on Espressif's `libphy`. Open PHY, Wi-Fi and the classic ESP32 are not planned |
| [eSpDR](https://github.com/h0m3us3r/eSpDR/tree/f279bf82) | S3 playback engine and receive ring | Its terms at the revision you use. That the engine finishes doesn't prove RF output |
| [ESP32-CSI](https://github.com/StevenMHernandez/ESP32-CSI-Tool) and [Espressif CSI](https://github.com/espressif/esp-csi) | Channel estimates from Wi-Fi packets | Estimates per subcarrier are not ADC samples |
| [timestamps-unchained](https://github.com/tum-itsec/timestamps-unchained) | Bare-metal access and Wi-Fi hardware timestamps | [What we know about such timestamps](RX_MAC_TIMESTAMPING_RESEARCH.md) |
| [Baremetal_esp32s3_nosdk](https://github.com/Chalandi/Baremetal_esp32s3_nosdk) and [cpq/mdk](https://github.com/cpq/mdk) | Start-up without an SDK | Which chips they cover |
| [esp-hal](https://github.com/esp-rs/esp-hal) (MIT or Apache-2.0) | Bare-metal Rust for both CPU families, including DMA | What its radio support depends on |
| [ESP-DSP](https://github.com/espressif/esp-dsp) (Apache-2.0) | S3 assembly and [benchmarks](https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html) | It is made for ESP-IDF. Of our kernels, we have only compared [the FIR filter](BENCH_RESULTS.md#a-filter-and-usb-for-60-s-beside-esp-idf-l3) with it |
| [ESP-IDF](https://github.com/espressif/esp-idf/tree/v5.3/components) | Continuous ADC, DMA, USB drivers and packet radio | The licences of its closed radio libraries, apart from those of the drivers |
| [esptool-js](https://github.com/espressif/esptool-js) and [esp-web-tools](https://github.com/esphome/esp-web-tools) | Flashing from a browser | [Our page](BROWSER_SCOPE.md) also decodes EBM1, and asks no other server for anything |
| [esp-claw](https://github.com/espressif/esp-claw) | An AI agent on the chip itself, with Wi-Fi, chat and scripting, for S3, P4, C5 and S31. Read at commit `497c316a`, not run here | It needs 8 MB of flash and 8 MB of PSRAM. Our `mcp_rpc` does another job: nothing without a PC, but in at most 20.5 KiB, without PSRAM and without keys on the chip |
