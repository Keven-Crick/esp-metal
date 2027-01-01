# Responsible use and local radio law

A register setting is not permission to go on air. You are responsible for
local spectrum rules, licensing, permitted bands, power including antenna gain,
duty cycle, unwanted emissions and equipment certification. Changing firmware
can invalidate a module's approval. Get permission before transmitting. Start
with a rated dummy load and shielding, check leakage, and stop immediately if
you cause interference. Respect privacy and laws on receiving, recording and
sharing signals. Use only your own equipment or equipment you may operate.

Work within voltage, current and temperature ratings. Check pin assignments,
back up flash and keep a recovery path. Firmware can damage hardware or erase
data. Provided without warranty under the accompanying licenses; this is not
legal advice.

## Pick the right image

Never flash any `*_ram.bin`. A `*_flash.bin` replaces boot data at 0x0 on S3 and C3, 0x1000 on classic ESP32 or 0x2000 on ESP32-C5. Back up and verify first. The S3 flash instrument destroys PSRAM contents; see [warm handoff](baremetal/OPI.md). The older image names below refer to historical tests.

* Never write a `*_zerosdk_ram.bin` to flash. These experiments change watchdog, interrupt and peripheral state until reset. Keep a hardware reset path and a verified backup. Do not run them unattended or in safety-critical systems. Leave GPIO25 and GPIO32 free for the classic ESP32 test except for the optional documented loopback.
* Installing a `*_bench.bin`, `*_leapfrog.bin` or Pico 2 W UF2 overwrites flash. Match the exact chip, wiring and storage layout. Keep private backups off the board. A byte-for-byte comparison on the three RAM runs is not a promise about other programs or hardware.
* The Heltec WiFi LoRa 32 V4.3 transmits near 868 MHz by itself whenever its stock firmware starts: about every 7 seconds for at least the first 45 seconds. It may then go quiet and start again later. Restoring that firmware and resetting the board puts it on the air. [`APP=heltec_park`](docs/RF_EVIDENCE.md#transmit-protection) keeps it quiet instead.
* Never connect two outputs together or drive an unpowered input. Power down before changing wiring. See the [external reference setup](docs/EXTERNAL_BENCH_WIRING.md).
