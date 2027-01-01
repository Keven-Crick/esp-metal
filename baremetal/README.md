# Two deployments, one core

A `TARGET=ram` image leaves the flash alone and runs until the next reset. A `TARGET=flash` image starts after every reset. From this folder, with Espressif GCC `esp-14.4.0_20261030` on the `PATH`:

```bash
make CHIP=esp32 TARGET=flash APP=starter
```

The defaults are `c3`, `ram` and `starter`. `MAIN=main.c` takes your own program. Beside the `.bin`, `build/` gets a `.json` with its sizes and SHA-256, and the `.elf`, `.map` and `.asm`.

## The programs

28 programs make 104 images. They have both targets and start on their own, unless it says otherwise. No image for `c6` or `p4` has run on a board yet.

| `APP` | `CHIP` | What it does |
|---|---|---|
| `starter` | `s3`, `c3`, `esp32`, `c6`, `p4` | Prints its uptime |
| `mcp_rpc` | `s3`, `c3`, `esp32`, `c6`, `p4` | Answers an [AI agent](../docs/MCP.md) or the [oscilloscope page](../docs/BROWSER_SCOPE.md) |
| `instrument` | `s3`, `c3`, `esp32` | Checks [interrupts](IRQ.md) and the [second core](CPU1.md), and sends test data ² |
| `sci_instrument` | `s3`, `c3` | Frequency counter and ADC scope. On the S3 also an older 40 MHz capture and a logic analyzer ² |
| `edma40_zero_discard` | `s3` | [Eight lanes at 40 MHz into PSRAM](../docs/BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4) ² |
| `live_scope` | `s3` | [One ADC pin without gaps](../docs/BROWSER_SCOPE.md#without-gaps-live_scope). `G` starts, `S` stops |
| `capture_stream` | `s3` | [Lossless captures over USB](../docs/USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3) ¹ |
| `otg_stream` | `s3`, only RAM | The same [over the other USB controller](../docs/USB_THROUGHPUT.md#over-the-other-usb-controller-otg_stream) |
| `gfx_bench`, `gfx_amoled18` | `s3` | Drawing and sound: without a display, and with the Waveshare AMOLED |
| `audio_i2c` | `c3` | Sound and I2C |
| `dac_audio` | `esp32` | Sound from the DAC, with both cores |
| `dsp_rmt` | `s3`, `c3` | FFT and RMT pulses, on the S3 also MCPWM |
| `sec_bus` | `s3`, `c3` | AES, SHA, random numbers, CAN, SPI, UART and RTC memory |
| `toolkit_stress` | `s3`, `c3` | Three DMA channels and most peripherals at once |
| `accel_suite` | `s3`, `c3`, `esp32` | Codec and RSA. With two cores also their interrupts and the pulse counter |
| `split_bank`, `split_bank_bench` | `esp32` | [Two cores at full speed](../docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank) |
| `pie_dsp_bench` | `s3` | Vector kernels against plain C |
| `sdr_dsp_bench` | `s3`, `c3`, `c5`, `c6` | [Software radio with a computed signal](../docs/TOOLKIT_GUIDE.md#10-software-radio-dspsdr_decimh-appsdr_dsp_bench) ¹ |
| `rf_sense` | `s3`, `c3`, `esp32`, `c5`, `c6` | [Motion and breathing](../docs/TOOLKIT_GUIDE.md#11-motion-and-breathing-dsprf_senseh-apprf_sense): a self-check, and on the first three, `G` starts it on an ADC pin |
| `rx_timing` | `s3`, `c3`, `c5`, `c6` | Compares the chip's clocks with each other and with USB |
| `sx1262_rx`, `heltec_park` | `s3` | [Receive only](../docs/RF_EVIDENCE.md), or keep quiet, on the Heltec WiFi LoRa 32 V4.3 |
| `bringup` | `c5` | Checks clocks, memory, flash and pins, without radio ² |
| `live_sdr`, `c5_iq_probe`, `rf_rx` | `c5`, only RAM | [Receivers for 2.4 and 5 GHz](../docs/C5_RADIO.md) ¹, `rf_rx` ² |

¹ Waits for an ASCII `G`. ² Also wants a byte `0x06` within 10 seconds after each packet. The classic ESP32 waits for neither.

## Before you run them

* **[Back up](../SKILL.md#backup-first) before you write flash.** Don't run them unattended, and reset the board after use. None of them transmits.
* **Some overwrite the PSRAM:** on the S3 `edma40_zero_discard`, `sci_instrument`, `toolkit_stress` and, from flash, `instrument` all 8 MiB, and `sx1262_rx` 2 MiB. On the C5 `bringup` writes 32 bytes. Those with 8 MiB restore its mode before they end. If one is cut off, other firmware can fail until the power has been off ([why](OPI.md)).
* **Output** is text, `WHO1` and `EBM1` frames. Reject a missing or damaged frame. In WHO1, chip revision and PSRAM are what the program expects, not what it measured. The classic ESP32 sends at 115,200 baud, 8N1. Opening the port again can reset a board.

`make check` tests the code on a PC. `bash tools/matrix_all.sh` builds all images twice and compares ELF, bin and manifest. [PILLARS.md](PILLARS.md) says which files are behind each part.
