# Offline receive adapter

Copy just `ebm_rx_bridge.py`. It imports only Python standard libraries. It
never opens a device or sends commands. Feed one complete EBM1 v1 data frame
at a time. `receive('adc', frame)` returns sequence and signed raw 16-bit
samples; `receive('usb_iq', frame)` returns sequence and packed IQ bytes.
`receive('pll_mhz', integer)` and `receive('gain', integer)` validate measured
metadata, not settings. Drop PermissionError and ValueError events; never
forward them. Reject close, overflow and compressed Rice frames here; use the
stream reader separately to check sequence gaps and final counts.

For [Observatory records](https://github.com/Keven-Crick/esp32-space-observatory/blob/main/docs/DECODERS.md#the-recording-format),
append the bytes returned by `record` in capture order. Supply real board
metadata separately: EBM1 cannot establish sample rate or polarity. Only use
16,380 unclipped 16 MS/s pairs, signed I low nibble, already negated Q high,
with measured start and duration normalized to 160 MHz cycles, timer in us,
Unix host seconds as float, slot, gain, tuning MHz, shift and removed DC.
Do not label scalar SAR samples as radio IQ. No live integration implied.
