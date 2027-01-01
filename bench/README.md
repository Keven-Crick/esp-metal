<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Bench checks

Host tools and test firmware for checks that need a real board. They are not part of the library, and the image counts elsewhere in these docs do not include them.

## Before a board is touched

Every tool takes a board file ([example](board.example.json)) and refuses to go on unless:

* the USB device behind the port has the expected ids and serial. A tty number is not an identity: it can change when a board is replugged.
* the board's lock is free and no other program has the port open
* the chip's own MAC matches, checked again in the output of every esptool command

esptool is run so that it sees only that one port.

**Back up first.** `custody.py BOARD.json --out DIR --new-backup FILE` reads the whole flash twice and keeps it only if both reads agree. Name that file and its hash in the board file. No tool writes to a board without them.

**Put the board back.** `restore.py BOARD.json --out DIR` writes back the first 64 KB, because test images never reach further, and lets the chip compute a checksum of its whole flash. If that is wrong, it writes everything. The board is only restarted after the checksum matches. Before you give a board back, run `custody.py` without `--new-backup`: it reads the flash out and compares every byte.

**A board whose own firmware transmits** must not find that firmware after a test, or after a power loss. Add `silent_image` and `silent_image_sha256` to its board file. That image then takes the bootloader's place whenever the board is put back, and the rest of stock stays where it is.

## Load an image for a program of your own

This needs no board file, only the port:

```sh
python3 -B bench/run_image.py "$PORT" my-app/build/ebm_s3_starter_ram.bin && python3 my_check.py "$PORT"
```

The image goes into RAM and keeps running, and the flash stays as it is. Afterwards the port is free. Your program can open it as usual, with `serial.Serial(PORT, 115200)`. That does not reset the board, as long as your program leaves DTR and RTS alone. It is the same loader as in the [MCP server](../docs/MCP.md): it refuses a port that another program uses, an image for flash and one for another chip. Call it with the Python that has esptool.

**On a board with a CP2102 USB chip,** let your program wait 0.3 s after it has opened the port, and then call `reset_input_buffer()`. Otherwise, the same line can come thousands of times first. With our classic ESP32 and 20 lines per second, that happened in 4 of 20 openings, and in none of 20 with the wait. The repeats ended 0.19 s after opening at the latest. `reset_input_buffer()` without the wait did not help.

## Run an image and keep everything it prints

```sh
python3 -B bench/run_image.py my_s3.json ebm_s3_accel_suite_ram.bin --out run --name accel_ram
python3 -B bench/run_image.py my_s3.json ebm_s3_accel_suite_flash.bin --out run --name accel_flash --flash 0x0 --boots 2
```

* **From RAM** nothing is written. Afterwards the chip computes a checksum of its whole flash, which has to be the same as before.
* **From flash** every boot follows a hard reset. The board's own firmware goes back at the end.
* **Options:** `--go` is for images that wait for `G`, `--until` for images that never print `DONE`. The other options are explained at the top of the file.
* **`rpc_check.py`** takes the same arguments for `mcp_rpc` images. It calls all seven tools through `host/mcp_server.py` and checks the answers. **It drives a few pins, listed in `PINS`, so nothing may be connected to them.** It checks the GPIO and PWM pins first: a free pin follows the chip's weak pull-up and pull-down. If one does not, the tool stops and drives nothing.

**On ESP32-S3 and ESP32-C3 every run starts at the core voltage that the chip has after power-up.** A USB reset keeps the voltage that the last firmware set, and stock firmware raises it. An image that forgets to raise it would then pass here and stop at somebody's real power-up. One of our own faults [stayed hidden that way](../docs/BENCH_RESULTS.md#starting-after-a-real-power-up).

## When an ESP32-C5 stops starting from flash

**This can happen with any firmware, not only with ours.** An ordinary USB reset during a flash read can leave the internal bus stuck. The boot ROM then hangs at its first read from flash until its watchdog resets it, over and over. Nothing starts any more, not even the board's own firmware. The ROM loader still works, so images run from RAM, and flash can be written.

**To get the board back,** let the watchdog reset the whole chip. No plug is needed, and the tools here end every run on a C5 this way:

```sh
esptool.py --chip esp32c5 --port PORT --no-stub --after watchdog_reset read_mac
```

**To prevent it,** clear bit 1 of `PCR_RESET_EVENT_BYPASS` (`0x60096174`). It is set after power-up and exempts the bus from USB and watchdog resets. Our C5 images clear it when they start, as ESP-IDF does since v5.5.2. USB resets keep the setting, so it also protects whatever is flashed next, until the power goes off. The web console clears the bit too, before it loads anything.

**Espressif knows about it.** The [source of ESP-IDF](https://github.com/espressif/esp-idf/blob/v5.5.2/components/bootloader_support/src/esp32c5/bootloader_esp32c5.c) says that clearing the bit prevents "bus freezing caused by an incorrect MSPI core reset in ROM". Firmware built with an older version does not clear it. The board we measured came with such firmware, built with v5.5.1. Espressif's [list of errors in the ESP32-C5](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32c5/) did not mention it on 2026-12-31.

Measured on 2026-12-31 on one XIAO ESP32-C5 with chip revision v1.0, as the share of cases in which nothing started from flash any more:

| Test | Bit set, as after power-up | Bit cleared |
|---|---|---|
| USB reset while a program reads flash all the time | 10 of 10 | 0 of 10 |
| Two USB resets 7 to 9 ms apart, stock firmware in flash | 15 of 48 | 0 of 48, after our bring-up image had run once |
| One more USB reset on a board that already hangs | 8 of 8 | 0 of 8 |
| Flash written from the web console while a program reads flash all the time | 5 of 5 | 0 of 5 |

## A signal with a known fault, from another board

The scope's own test signal comes from inside its chip. This one comes through a wire, from a classic ESP32 with a clock of its own: 0.5 ms high, 0.5 ms low, and about every 2 seconds one pulse of 1.5 ms. The program starts and keeps running on a real ESP32, but nobody has measured its pulses yet.

```text
Classic ESP32                    XIAO ESP32-S3

GPIO26 ------ 1 kOhm ------+------ D0
                           |
                       2.2 kOhm
                           |
GND -----------------------+------ GND
```

Connect GND first. Both boards work with 3.3 V, but Espressif specifies the ADC of the ESP32-S3 only up to 3.1 V. The two resistors make about 2.3 V out of 3.3 V. Without the 2.2 kOhm, the top of the signal can be cut off at the highest reading, 4,095. The 1 kOhm also protects both pins if the XIAO's own firmware drives D0.

1. **Start the scope first,** so that D0 is an input: open `web/index.html`, press **Try in RAM** and switch **Test signal** off.
2. **Start the pulses:**

   ```sh
   make -C baremetal CHIP=esp32 TARGET=ram APP=starter MAIN=../bench/firmware/pulse_source_main.c OUT=/tmp/pulses
   esptool --chip esp32 --port PORT --no-stub --after no-reset load-ram /tmp/pulses/ebm_esp32_starter_ram.bin
   ```

3. **Catch the fault:** switch **Stop at an unusual pulse** on and press **Repeat**. After some seconds the page should stop at one pulse of 75 samples among pulses of 25, at 50,000 samples per second. One sample more or less is normal, because the two clocks are independent.
4. **When you are done,** reset the ESP32 before you give the XIAO back.

## Does an image start from real power-up?

A USB reset is not a power-up: it leaves the always-on section running. `power_watch.py` records the real thing while somebody unplugs boards by hand, in any order and at any time.

```sh
make -C baremetal CHIP=s3 TARGET=flash APP=starter MAIN=../bench/firmware/power_report_main.c OUT=/tmp/power
python3 -B bench/power_watch.py my_s3.json,/tmp/power/ebm_s3_starter_flash.bin,0x0 --out run --need 2
```

The image prints one line a second: what last reset the chip, whether marker words in RTC memory survived, and its uptime. It never starts a radio. The tool checks the whole flash, loads the image, resets the board twice as a control, prints `READY`, and then only listens. Give every session its own `--out` folder: a new one overwrites the old.

A start counts as power-on when the board was off USB for at least 2 seconds and the image, by its own uptime, started after the board had left. On S3, C3 and C5 the markers must also be lost and the reset cause must be `01`. The control shows that a USB reset keeps the markers and gives cause `15`.

* **Offsets:** `0x0` for S3 and C3, `0x1000` for the classic ESP32, `0x2000` for C5 (build that one with `CHIP=c5 APP=bringup`).
* **Classic ESP32:** its USB chip resets it through the enable pin, which powers the whole chip down. Measured with pulses from 0.2 ms to 2 s: the markers were gone and the cause was `01` every time. So there only the time off USB and the moment of the start show that the board was unplugged.
* **Leaving USB is not losing power.** Switching a port off in software never cut the power on the two machines tried here. Plugging another board into the same hub made its neighbours drop off USB for 0.4 s while one of them demonstrably kept its power. Such a return is not counted.
* **A silent board is a failed start,** even if the image is running. If nothing arrives within 8 seconds, the boot is listed under `silent_boots`, and the tool ends with an error, no matter how many good starts follow. On S3, C3 and C5 it also reads what the image left in RTC memory: whether it started, how long it ran, and how many of its reports were stuck.
* **A board with a silent image** is tested with that image itself, so nothing else ever goes into its flash:

```sh
python3 -B bench/silent_image.py my_heltec.json --out run --power 2
```

That leaves a mark in RTC memory and proves that a USB reset keeps it. After the unplugging the image must be running with its pins right, and the mark must be gone. If only the mark is gone, that start has failed, and so has the test.

**What real power-ups have shown so far** is in the [bench results](../docs/BENCH_RESULTS.md#starting-after-a-real-power-up).
