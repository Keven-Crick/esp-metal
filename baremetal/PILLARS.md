<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Module map

Which files are behind each part, and which [programs](README.md) run them. For the functions that your own program can call, their chips and their evidence, see [what is ready to call](../docs/DEVELOPER_CAPABILITIES.md). Everything builds without an SDK on the start-up code in `core/`, or in `c5/`, `c6/` and `p4/`.

| Part | Files | Programs |
|---|---|---|
| Drawing | `gfx/`: `gfx.c`, `gfx_font8x8.c`, for the S3 `gfx_pie_s3.S`, and `screen.c` for strips sent by DMA | `gfx_bench`, `gfx_amoled18`, `toolkit_stress`, templates |
| Displays | `drivers/`: `spi_display.c`, `qspi_display.c` | The same |
| Sound | `audio/`: `audio_synth.c`, `audio_hw.c`, `audio_dac_lx6_isr.S` | `audio_i2c`, `dac_audio`, `gfx_bench` |
| Analog pins, PWM | `drivers/`: `ebm_adc.c`, `ebm_pwm.c` | [adc_pwm_main.c](../bench/firmware/adc_pwm_main.c) |
| Filters, FFT | `dsp/`: `pie_kernels_c99.c`, `pie_kernels_s3.S`, `fft_q15.c`, `fft_pie_s3.S` | `pie_dsp_bench`, `dsp_rmt` |
| Software radio, motion | `dsp/`: `sdr_decim.c`, `sdr_decim_s3.S`, `harmonic_sdr.c`, `rf_sense.c` | `sdr_dsp_bench`, `rf_sense` |
| 40 MHz capture | `sci/`: `zero_discard_audit.c`, `zero_discard_xip.c`. `drivers/opi_psram.c` | `edma40_zero_discard` |
| Older instruments | `sci/`: `edma40.c` (drops the first 8,192 samples), `la_rle.c`, `freq_cnt.c`, `sar_scope.c` | `sci_instrument` |
| Samples to the PC | `drivers/`: `capture_stream.c`, `usb_packets.c`, `dwc2_otg_s3.c`, `crc32c.c`, `ebm_telemetry.c`. `dsp/`: `rice_pie_s3.S`, `codec_pie_s3.S`. `../usb/src/` | `capture_stream`, `live_scope`, `otg_stream`, `accel_suite` |
| Two cores | `core/split_bank.h`. `drivers/`: `cpu1_rt.c`, `cpu1_entry.S`, `ebm_spsc.h`, `smp_ipc.c`, `smp_ipc_asm.S` | `split_bank`, `accel_suite` |
| Crypto, random numbers | `drivers/`: `crypto_hw.c`, `rsa_mpi_hw.c` | `sec_bus`, `accel_suite` |
| Pulses, motors, counting | `drivers/`: `rmt_hw.c`, `mcpwm_hw.c`, `pcnt_hw.c` | `dsp_rmt`, `accel_suite` |
| I2C, SPI, second serial port | `drivers/`: `i2c_master.c`, `i2c_devices.c`, `ebm_spi.c`, `ebm_uart.c` | `audio_i2c`, [spi_uart_irq_main.c](../bench/firmware/spi_uart_irq_main.c) |
| Interrupts, timing of your code | `drivers/`: `ebm_irq.c`, `ebm_probe.h`. Only to count ticks: `core/irq.c`, `core/vectors.S` | `spi_uart_irq_main.c`, `instrument` |
| Self-tests of CAN, SPI, UART | `drivers/`: `twai_hw.c`, `spi_uart_loop.c` | `sec_bus` |
| RTC memory | `drivers/rtc_persist.c` | `sec_bus` |
| MCP firmware | `drivers/mcp_rpc_core.c`, `apps/mcp_rpc_main.c` | `mcp_rpc` |
| SX1262, its 2 MiB PSRAM | `drivers/`: `sx1262_rx.c`, `quad_psram.c` | `sx1262_rx` |
| Radio of the C5 | `c5/`: `rf_rx.c`, `rf_math.c`, `stream.c` | `live_sdr`, `rf_rx`, `c5_iq_probe` |
| One receiver for S3, C6 and C5 | `radio/`: `ebm_radio.h`, `radio_*.c`, `s3_`, `c6_` and `c5_radio_backend.c` ([guide](../docs/RADIO.md)) | `bench/firmware/radio_*_main.c` |
| Clocks, noise floor | `radio/`: `rx_timing.c`, `radio_inspect.c` ([passive](radio/README.md)) | `rx_timing`, `gfx_bench` |
