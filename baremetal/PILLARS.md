<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Zero-SDK Bare-Metal Pillars

All pillars under `baremetal/` build freestanding (`-std=c99 -nostdlib -nostdinc -ffreestanding -Wall -Wextra -Werror`) on top of the dual-mode `core/` startup (`c5/` on the ESP32-C5) without ESP-IDF, Arduino, FreeRTOS, `libgcc`, or linked ROM API calls.

Check per-hash `L2`/`L3`/`L4`/`L5` verification tiers in [BENCH_RESULTS.md](../docs/BENCH_RESULTS.md) and [PROVENANCE.md](../docs/PROVENANCE.md) before citing any binary as silicon-verified. Read [DISCLAIMER.md](../DISCLAIMER.md) before flashing or connecting peripherals.

## Module Map

* **Scientific Instruments & Zero-Programmed-Discard EDMA (`sci/`, `drivers/opi_psram.c`):** `40 MHz x 8` Direct-EDMA OPI PSRAM capture with `8,192`-sample discard prefix (`APP=sci_instrument`), zero-programmed-discard (`disc=0`) IRAM-quiesced Flash XIP & hybrid SRAM->OPI-PSRAM GDMA chain (`APP=edma40_zero_discard`, verifying byte-`0` guard bits, `0` interior width errors after each lane's first observed transition, and `0`-error SRAM->PSRAM seam; distinct from VSYNC-phase-anchored absolute first-sample alignment), 8-channel `PIE` SIMD RLE logic analyzer, `PCNT`/`SYSTIMER` frequency counter, and `50 kS/s` `APB_SARADC + GDMA` oscilloscope.
* **Graphics & Display (`gfx/`, `drivers/spi_display.c`, `drivers/qspi_display.c`):** Portable C99 RGB565 core + ESP32-S3 `PIE` 128-bit SIMD span kernels (`fill`, `blit_opaque`, `blit_colorkey`, bit-exact `blend50`, `bswap16`, tilemap, `8x8` font), double-buffered SRAM strip and full-frame OPI PSRAM rendering, plus 1-wire SPI and 4-wire `20/40/80 MHz` QSPI `GPSPI2 + GDMA` dual-core ping-pong display drivers with OLED `SLPIN` thermal shutdown (`APP=gfx_bench`, `gfx_amoled18`, `toolkit_stress`). `gfx/screen.c` draws one strip while DMA sends the one before, on a single core (templates `game_2d` and `gfx_display`, `L3` without a display).
* **Audio (`audio/`):** 4-voice fixed-point polyphonic synth (`SINE`/`SQUARE`/`TRIANGLE`/`LFSR` + `ADSR`), `S3`/`C3` 1-pin `SDM` and `I2S0 + GDMA` CH1 stereo TX, plus classic ESP32 (`LX6`) 8-bit `DAC1` (`GPIO25`) + `TG0/T0` level-2 assembly ISR (`16/8 kHz`) with live `RTC_IO_PAD_DAC1[26:19]` readback trace (`APP=audio_i2c`, `dac_audio`, `gfx_bench`, `toolkit_stress`). `ebm_i2s_ring_start()` plays without an end (template `synth_audio`, `L3` without an amplifier).
* **DSP, Pulse & Motor Control (`dsp/`, `drivers/sar_adc_dma.c`, `rmt_hw.c`, `mcpwm_hw.c`):** Q15 Radix-2 DIT FFT (scalar + S3 `PIE` 128-bit SIMD), OS-free dual-core live `APB_SARADC -> SPSC -> CPU1 PIE FFT` pipeline, `RMT` NEC IR / WS2812B TX->RX engine, and `MCPWM0` `50 Hz` servo + `20 kHz` dead-time H-bridge + `CAP0`/`CAP1` (`APP=dsp_rmt`).
* **Analog pins and PWM to call (`drivers/ebm_adc.c`, `drivers/ebm_pwm.c`):** for programs of your own on the S3, C3 and classic ESP32. Single readings in millivolts, samples without a gap through GDMA channel 2 (S3, C3), and up to eight PWM channels from `LEDC` (six on the C3). `bench/firmware/adc_pwm_main.c` checks both on a real board.
* **Security, Industrial Buses & Persistence (`drivers/crypto_hw.c`, `twai_hw.c`, `spi_uart_loop.c`, `i2c_master.c`, `i2c_devices.c`, `rtc_persist.c`):** Hardware `AES-256` & `SHA-256`, RF-free `TRNG` health sampler (not NIST SP 800-90B certified), `TWAI` CAN 2.0B (`500 kbps` / `1 Mbps`), full-duplex `10/20/40 MHz` `GPSPI2 + GDMA`, `115.2k`/`921.6k`/`2 Mbps` `UART1`, fail-closed `I2C0` master + accessory ID probes (`CST820`, `ES8311`, `TCA9554`, `AXP2101`, `PCF85063`, `QMI8658`), and `RTC_FAST_MEM` warm-reset persistence + `WAITI`/`WFI` wake (`APP=sec_bus`, `toolkit_stress`).
* **Interactive USB/UART MCP Hardware RPC (`apps/mcp_rpc_main.c`, `drivers/mcp_rpc_core.c`):** 7-tool newline-delimited JSON-RPC firmware (`whoami`, `temp`, `gpio`, `pwm`, `adc`, `i2c_scan`, `scope`) with silicon-enforced protected-pin allowlists, `EBM1` CRC-32C waveform streaming, and zero PSRAM across `s3`, `c3`, and `esp32` (`APP=mcp_rpc`), paired with pure-stdlib [host/mcp_server.py](../host/mcp_server.py) and static browser console [web/index.html](../web/index.html).
* **Accelerators (`dsp/codec_pie_s3.S`, `drivers/smp_ipc.c`, `pcnt_hw.c`, `rsa_mpi_hw.c`, `../usb/src/iq_codec_*.c`):** lossless 16-bit sample codec with S3 `PIE` prediction, interrupts and `S32C1I` atomics between two cores, `PCNT` quadrature, threshold and glitch filter, and hardware RSA up to 2,048 bits next to a plain C version (`APP=accel_suite`).
* **Lossless capture (`drivers/capture_stream.c`, `usb_packets.c`, `crc32c.c`, `dsp/rice_pie_s3.S`, `../usb/src/iq_codec_rice.c`):** samples from memory to the PC over the ESP32-S3 USB port, in the `EBM1` format (`APP=capture_stream`). [Measurements and limits](../docs/USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3).
* **ESP32-C5 (`c5/`):** boot, serial and peripheral drivers for the Seeed XIAO ESP32-C5 (`CHIP=c5`, `APP=bringup`), without radio. Shares `core/crt0.S`, `layout.ld` and the image packer.
* **SX1262 (`drivers/sx1262_rx.c`, `quad_psram.c`):** receive-only driver over `GPSPI2 + GDMA` that passes only a fixed list of commands, plus the 2 MiB quad PSRAM of the ESP32-S3R2 (`APP=sx1262_rx`).
* **Passive Radio Inspection (`radio/`):** Strictly RX-only / passive (`0` RF TX registers). `TIMG0` clock ratio calibration, raw `TSENS` interlock, `SAR ADC1` noise floor (including classic ESP32 Hall/LNA disable + `CH5` weak mid-rail divider), and RX-only capture ring validation. See [radio/README.md](radio/README.md).

## Host & Full-Matrix Verification

```bash
make check
```

```bash
bash tools/matrix_all.sh
```
