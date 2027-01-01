# Two deployments, one core

From this directory with Espressif GCC `esp-14.4.0_20261030` on PATH:

```bash
make CHIP=esp32 TARGET=flash APP=starter
```

```bash
make CHIP=c3 TARGET=ram APP=mcp_rpc
```

Defaults: `c3`, `ram`, `starter`. `MAIN=main.c` substitutes your own entry. Supported `APP` targets (28 apps, 90 images, and 10 for the ESP32-C6 and 4 for the ESP32-P4):

* Core (`s3`, `c3`, `esp32`): `starter`, `instrument`
* Scientific instruments (`s3`, `c3`): `sci_instrument`
* Zero-programmed-discard `40 MHz x 8` XIP & hybrid SRAM->OPI-PSRAM EDMA (`s3`): `edma40_zero_discard`
* Graphics, audio, I2C and passive radio: `gfx_bench` (`s3`), `gfx_amoled18` (`s3`), `audio_i2c` (`c3`), `dac_audio` (`esp32`)
* DSP, RMT and MCPWM (`s3`, `c3`): `dsp_rmt` (`rmt` alias on `c3`)
* Crypto, TWAI, SPI/UART and RTC persistence (`s3`, `c3`): `sec_bus`
* Integrated PSRAM-PIE + 3-DMA concurrent stress (`s3`, `c3`): `toolkit_stress`
* Interactive USB/UART JSON-RPC & MCP bench server (`s3`, `c3`, `esp32`): `mcp_rpc`
* Lossless codec, dual-core IPC, pulse counter and RSA (`s3`, `c3`, `esp32`): `accel_suite`
* [Fast lossless capture over USB](../docs/USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3) (`s3`, starts when you send an ASCII `G`): `capture_stream`
* [One ADC pin without gaps](../docs/BROWSER_SCOPE.md#without-gaps-live_scope) (`s3`, starts when you send an ASCII `G` and stops with `S`): `live_scope`
* [Captures over the other USB controller](../docs/USB_THROUGHPUT.md#over-the-other-usb-controller-otg_stream) (`s3`, only `TARGET=ram`, with [otg_capture.py](../host/otg_capture.py) on the PC): `otg_stream`
* Receive-only SX1262 radio (`s3`, Heltec WiFi LoRa 32 V4.3): `sx1262_rx`
* Silent image that keeps the same Heltec board off the air: `heltec_park`
* Code in the second SRAM bank, so that two cores run at full speed (`esp32`): `split_bank`, `split_bank_bench`
* Vector DSP kernels against plain C (`s3`): `pie_dsp_bench`
* [Software radio with a computed signal](../docs/TOOLKIT_GUIDE.md#10-software-radio-dspsdr_decimh-appsdr_dsp_bench) (`s3`, `c3`, `c5`, starts when you send an ASCII `G`, with [sdr_bridge.py](../host/sdr_bridge.py) on the PC): `sdr_dsp_bench`
* [Motion and breathing from an ADC pin](../docs/TOOLKIT_GUIDE.md#11-motion-and-breathing-dsprf_senseh-apprf_sense) (`s3`, `c3`, `esp32`, and only its self-check on `c5`): `rf_sense`
* ESP32-C5 bring-up without radio (`c5`, Seeed XIAO ESP32-C5): `bringup`
* [Live receiver for 2.4 and 5 GHz](../docs/C5_RADIO.md) (`c5`, only `TARGET=ram`, receive-only, starts when you send an ASCII `G`, with [sdr_bridge.py](../host/sdr_bridge.py) or [sdr.html](../web/sdr.html) on the PC): `live_sdr`. `rf_rx` and `c5_iq_probe` measure the same radio
* The chip's clocks compared with each other and with USB (`s3`, `c3`, `c5`): `rx_timing`
* ESP32-C6, built but never run on a board (`c6`): `starter`, `mcp_rpc`, `sdr_dsp_bench`, `rf_sense`, `rx_timing`
* ESP32-P4, built but never run on a board (`p4`): `starter`, `mcp_rpc`

Only flash mode includes `core/xip.c`; only `s3` flash `instrument` includes `core/psram.c`, while `sci_instrument`, `edma40_zero_discard`, and `toolkit_stress` share `drivers/opi_psram.c` (with mandatory `MR8[2:0]=5` safe handoff). See [PILLARS.md](PILLARS.md), [TOOLKIT_GUIDE.md](../docs/TOOLKIT_GUIDE.md), and [backup and installation](../SKILL.md) before touching hardware. No radio TX initialization. Do not run unattended. Keep the ROM-selected native USB PHY or classic WROOM UART0 at 115200 8N1. Preserve the flash pins. Reopening a reader can reset a native device or pulse DTR/RTS on a CP2102 bridge.

The starter runs without commands. The core `instrument` first samples temperature, runs [the IRQ control](IRQ.md) and on Xtensa tests [CPU1](CPU1.md). On native USB, `instrument`, `sci_instrument`, `edma40_zero_discard`, `capture_stream`, `sdr_dsp_bench` and the C5 `bringup` print `Send G to start` and wait for one ASCII `G`. All but `capture_stream` and `sdr_dsp_bench` then need one byte `0x06` within 10 seconds after each framed packet. The classic ESP32 waits for neither. `rf_sense` checks itself first. Then `G` starts live sensing, and any other byte stops it. `mcp_rpc` emits `WHO1` + `RPC_READY` and answers newline-delimited JSON requests for [host/mcp_server.py](../host/mcp_server.py). Other apps (`gfx_bench`, `gfx_amoled18`, `audio_i2c`, `dac_audio`, `dsp_rmt`, `sec_bus`, `toolkit_stress`, `accel_suite`, `sx1262_rx`) stream non-blocking diagnostics, `WHO1`, and `EBM1` frames automatically after boot. Separate diagnostics from binary records and reject any missing or bad frame. WHO1 revision and fitted PSRAM are profile fields, not probes; SPI1 `0x9F` identifies flash capacity. Always reset after use.

**Destructive PSRAM apps:** `s3` flash `instrument`, `sci_instrument`, `edma40_zero_discard`, and `toolkit_stress` overwrite `8 MiB` OPI PSRAM and restore `MR8[2:0]=5` (`32 B` hybrid burst) before exit. Read [OPI](OPI.md) first. A failed or interrupted run can leave incompatible settings across a chip reset. `sx1262_rx` overwrites the 2 MiB quad PSRAM of its board, and the C5 `bringup` app overwrites 32 bytes. The standalone `starter` and `mcp_rpc` apps do not initialize PSRAM.

To check that builds are reproducible, build the 12 core images or all 104 twice and compare ELF, bin and manifest:

```bash
bash tools/matrix.sh
```

```bash
bash tools/matrix_all.sh
```

```bash
make check
```

```bash
make clean
```
