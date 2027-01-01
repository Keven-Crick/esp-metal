# External reference and analog loopback | Keven Crick

**RP2350 status: compiled & host-vector-verified, not yet physically wired.** The proposed wiring is for an independent receiver, not a configuration of the self-driven example programs. No ESP32 input-only firmware is supplied for this test. Read [DISCLAIMER.md](../DISCLAIMER.md) first.

**Use a separate input-only capture setup, never the self-driven S3 comparison image.** These two experiments are independent. The map is for exposed development headers, not the AMOLED board or a display connector. Use one receiver at a time. With power off, match silkscreen GPIO numbers, not header positions. On Pico, USB connector up, component side facing you, pin 1 is top left. The numbered pins below are on the left. Use soldered headers, short jumpers and preferably 330 ohms in series with each signal at the Pico. Connect GND first and remove it last.

| Pico physical | 3.3 V output | Function / capture bit | ESP32-S3 DevKitC-1 N16R8 input | ESP32-WROOM-32 DevKit LX6 input |
|---|---|---|---|---|
| 3 | GND | reference | GND | GND |
| 4 | GP2 | MOSI / 0 | GPIO4 | GPIO18 |
| 5 | GP3 | inverted MOSI / 1 | GPIO5 | GPIO19 |
| 6 | GP4 | frame marker / 2 | GPIO6 | GPIO21 |
| 7 | GP5 | CS_n / 3 | GPIO7 | GPIO22 |
| 9 | GP6 | SCLK / 4 | GPIO8 | GPIO23 |

Only 3.3 V CMOS logic to 3.3 V inputs, never 5 V. Power both boards independently by USB. **Do not join 3V3 outputs, VBUS, VSYS or VIN.** Do not let the Pico drive an unpowered receiver. Disable pulls and output drivers on the receiver; do not use a board with other loads on these nets. No strap, USB or memory GPIO is required on the receiver. If the receiver is not on the specified header board, stop rather than guessing. Disconnect before restoring normal firmware.

**Separate LX6 analog test:** With both boards powered off, remove Pico jumpers. On the classic LX6 only, connect GPIO25 (DAC1 output) through 1 kOhm to GPIO32 (ADC1 channel 4 input), same board ground. No other voltage source or pull on GPIO32. Start near midscale, select suitable attenuation, avoid clipping, compare against a constant-code control, and record actual conversion rate. For a coherent sine, ENOB = (SINAD in dB - 1.76) / 6.02. This is DAC plus ADC loopback, not isolated ADC ENOB; an 8-bit DAC can dominate it.

## Drive and blind protocol

The release UF2 replaces flash contents if installed. Only use a backed-up or dedicated Pico 2 W with permission. No installer runs automatically. This is an RP2350 RISC-V image, not RP2040. GP6 nominal 100 kHz, idle low at initialization. PIO0 changes GP2..5 with the falling phase; sample on rising edges. A repeating 5.28 ms frame has 16 high-CS preamble bits (0xd391 MSB first, marker high for the first bit), then 512 low-CS data bits. Each data bit is the high product bit from one xorshift64* step. Repetition makes complete-frame losses undetectable. No entropy or security claim.

1. The source operator holds the UF2. Give the acquisition operator only the `.commit` (SHA-256 of the eight little-endian seed bytes) before capture. The seed is embedded, not secret against someone with the image. For a new blind trial use a fresh build, not an already shared image.
2. Capture uniformly at 1 MS/s or faster for at least 16 ms. Pack levels as bits 0..4 above, one byte per sample with upper bits zero, no header. Do not round off or discard any phase within the recording. Freeze the file, SHA-256, sample rate and commit before reveal.
3. Reveal the matching UF2 or the eight little-endian seed bytes. Reject a mismatch, missing full frame, malformed clock or unstable symbol. Report edge skew separately. Do not edit the trace. A pass does not certify an absolute timebase.

From `tools/rp2350_blinded_ref/`, with the captured bytes and the matching release files in the current directory:

```bash
python3 -B verify_blinded_capture.py trace.bin rp2350_blinded_ref.commit rp2350_blinded_ref.uf2 --sample-hz 1000000
```

## Check the generator without connecting hardware

In the same source directory, with `riscv32-esp-elf-` tools on PATH and `out` not yet present, build a new image. It has its own random seed and commitment, so its digest will differ from the release.

```bash
sh build.sh out
```

On a little-endian host, build the frame generator as a native program:

```bash
cc -std=c99 -O2 -DHOST_VECTOR generator.c -o vector
```

```bash
python3 -B check_vector.py out/rp2350_blinded_ref.uf2 ./vector
```

The release image has 608 linked bytes in three UF2 blocks. With the native C words sampled in software at 1 MS/s, the verifier accepted one complete frame plus two partial frames, 1,535 payload rising edges. It rejected a changed symbol, wrong seed, wrong commitment and a short recording. This checks the symbol calculation, not the boot ROM, PIO hardware or wiring.
