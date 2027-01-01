<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Passive Radio Clock, Analog, and RX-Only Ring Inspection

**Strictly RX-only and passive.** Zero RF transmit registers, zero power amplifier
enables, and zero proprietary PHY blobs are referenced or linked anywhere in this
module. Read [DISCLAIMER.md](../../DISCLAIMER.md) before connecting antennas or
RF frontends; you are responsible for local spectrum law and licensing.

## Scope Boundary

1. **Included here (zero-SDK TRM inspection):**
   - `TIMG0_RTCCALICFG` clock ratio measurement against nominal 40 MHz XTAL (`S3`, `C3`, classic `ESP32`).
   - Read-only `SYSTEM`/`RTC_CNTL` clock register snapshots.
   - Raw die temperature interlock (`TSENS` via `core/sensor.c`).
   - `SAR ADC1` single-shot thermal noise-floor statistics (fixed-point Q8 mean and variance, zero float, zero `libgcc`).
   - Space Observatory RX-only capture-ring contract (`ebm_rx_ring_desc_t`) enforcing `EBM_RX_ONLY_MAGIC`, `tx_reg_count == 0`, `CLOSED_PHY == 0`, and explicit separation between `EBM_RX_KIND_SAR_SCALAR` and `EBM_RX_KIND_BASEBAND_IQ`.
2. **Explicitly excluded (closed-PHY boundary):**
   - No Wi-Fi/BLE/802.15.4 baseband transmit or receive initialization.
   - Never label scalar `SAR ADC` samples as baseband radio `I/Q` when forwarding `EBM1` frames to `bridges/observatory_rx_adapter`.

The driver that does tune a receiver is [drivers/sx1262_rx.c](../drivers/sx1262_rx.c). [What it has shown so far](../../docs/RF_EVIDENCE.md).
