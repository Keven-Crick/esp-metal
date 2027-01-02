<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Radio

**Nothing in this folder transmits.** Read [DISCLAIMER.md](../../DISCLAIMER.md) before you connect an antenna. You are responsible for local spectrum law and licensing.

| Files | What they do |
|---|---|
| `ebm_radio.h` with `radio_math.c`, `radio_core.c`, `radio_capture.c`, `radio_stream.c`, `s3_radio_backend.c`, `c6_radio_backend.c` and `c5_radio_backend.c` | The receiver inside the ESP32-S3, ESP32-C6 and ESP32-C5: tune it and get raw samples. [How to use it, and what has come in so far](../../docs/RADIO.md) |
| `rx_timing.h`, `rx_timing.c` | Compare the clocks inside a chip. [Results](../../docs/RX_MAC_TIMESTAMPING_RESEARCH.md) |
| `ebm_radio_inspect.h`, `radio_inspect.c` | Look at clocks, temperature and the noise of the ADC, without a receiver. See below |

For the SX1262 on a Heltec board there is [drivers/sx1262_rx.c](../drivers/sx1262_rx.c). [What each of the radios has shown](../../docs/RF_EVIDENCE.md).

## Inspection without a receiver (`radio_inspect.c`)

It never switches a radio on, and it writes no register of one.

* The ratio of the clocks from `TIMG0_RTCCALICFG`, against the 40 MHz crystal (ESP32-S3, ESP32-C3 and classic ESP32).
* The clock registers of `SYSTEM` and `RTC_CNTL`, only read.
* The temperature of the chip, with a limit (`TSENS` through `core/sensor.c`).
* Mean and variance of the noise of `SAR ADC1`, in whole numbers and without `libgcc`.
* The description of a ring of received samples (`ebm_rx_ring_desc_t`), for the adapter of the Space Observatory. It checks `EBM_RX_ONLY_MAGIC`, `tx_reg_count == 0` and `CLOSED_PHY == 0`, and keeps values of the ADC (`EBM_RX_KIND_SAR_SCALAR`) apart from I and Q of a radio (`EBM_RX_KIND_BASEBAND_IQ`). Never pass off the one as the other in `EBM1` frames.
