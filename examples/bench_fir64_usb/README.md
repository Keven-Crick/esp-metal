<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# A filter and USB for 60 s: esp-metal beside ESP-IDF

Two programs for the ESP32-S3 make the same samples, filter them with the same 64 taps and send every result to the PC for 60 s. One uses the drivers of this project. The other uses ESP-IDF with Espressif's filter library esp-dsp, first the usual way and then as fast as we could make it. [verify.py](verify.py) loads them, records what they send, and compares every sample with the one that it has computed itself.

**On our board, with ESP-IDF tuned well, the filter of esp-metal was still about 5.4 times as fast as esp-dsp, and both were about even over USB.** [All results, and what they do not show](../../docs/BENCH_RESULTS.md#a-filter-and-usb-for-60-s-beside-esp-idf-l3)

## What you need

* **A board with an ESP32-S3** whose USB port leads straight to the chip, such as a XIAO ESP32-S3. It does not need PSRAM. Connect nothing else to it.
* **Linux.** Over USB Serial/JTAG, macOS should work too, but nobody has tried it yet.
* **For esp-metal:** Espressif's compiler. `python3 scripts/doctor.py --install-toolchain --chip s3` gets it.
* **For the other half:** ESP-IDF, in a development version of v6.2 from July 2026. Step 2 gets exactly that one. With its own compiler it takes 3 GB.
* **A Python with esptool 5.** ESP-IDF has one. Without ESP-IDF, `python3 scripts/doctor.py` says how to get it.

**Everything runs from RAM.** The flash stays as it is, and the RESET button brings the board's own firmware back.

## Run it

All commands start in the main folder of this project.

**1. Build esp-metal first,** in a shell without ESP-IDF. Otherwise `make` takes ESP-IDF's compiler, because that is on the `PATH`.

```bash
make -C examples/bench_fir64_usb
```

**2. Get ESP-IDF,** into a folder beside this project:

```bash
git init ../esp-idf && cd ../esp-idf
git remote add origin https://github.com/espressif/esp-idf.git
git fetch --depth 1 origin 25fe69f946311abdaf9ad56591f25fedbc20ac98
git checkout FETCH_HEAD
git submodule update --init --recursive --depth 1
./install.sh esp32s3
cd -
```

With this version, both images came out byte for byte as we measured them. If you already have the release v6.1.1, take that instead: in 7 tests of 5 s over USB Serial/JTAG, it was just as fast. Its variant over USB OTG builds too, but has not run on a board yet.

**3. Build the other half.** The last command makes the variant over USB OTG.

```bash
. ../esp-idf/export.sh
idf.py -C examples/bench_fir64_usb/esp_idf -B build/fir64/idf_serial build
idf.py -C examples/bench_fir64_usb/esp_idf -B build/fir64/idf_otg -DBENCH_OTG=1 build
```

**4. Test over USB Serial/JTAG.** These are 10 tests and take about 11 minutes. With `--quick`, each one takes 5 s instead of 60. First set `PORT` to the path of your ESP32-S3. `ls /dev/serial/by-id/` lists all boards, and yours is the one that appears when you plug it in.

```bash
PORT=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AA:BB:CC:DD:EE:FF-if00    # on macOS: /dev/cu.usbmodem and a number
python3 examples/bench_fir64_usb/verify.py "$PORT" build/fir64/esp_metal_serial.bin build/fir64/idf_serial/fir64_idf.bin
```

**5. Test over USB OTG.** These are 4 tests and take about 5 minutes. Linux gives such a device only to root, so first allow it for the group `dialout`:

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="1209", ATTR{idProduct}=="0001", GROUP="dialout", MODE="0660"' | sudo tee /etc/udev/rules.d/60-esp32-s3-otg.rules
sudo udevadm control --reload
python3 examples/bench_fir64_usb/verify.py "$PORT" build/fir64/esp_metal_otg.bin build/fir64/idf_otg/fir64_idf.bin
```

These programs take the USB port away from the serial port and give it back at the end of each test. If one of them hangs, a watchdog resets the chip after 80 s. So wait, and do not unplug the board.

**What has to come out:** `Everything is right.`, and two tables. Each stream has to be complete, with every sample right. How fast it is depends on your PC, too.

## The tests

A letter starts each of them. `--only CV` picks some. `--save FOLDER` keeps the recordings, and `--check` looks at them again.

| Letter | Filter | Way to USB |
|---|---|---|
| **esp-metal** | | |
| `D` | alone, on one core and on both | |
| `C` | `ebm_pie_fir_run()` | `ebm_usb_write()` |
| `U` | none | the same |
| **ESP-IDF, USB Serial/JTAG** | | |
| `D` | alone: one call of esp-dsp, and 16 filters in turns | |
| `C` | one call of esp-dsp | ESP-IDF's driver with a buffer of 33 KB. This is the usual way |
| `V` | 16 filters in turns | ESP-IDF's driver with a buffer of 61 bytes |
| `X` | 16 filters in turns | an interrupt of our own |
| `U`, `W`, `Y` | none | as in `C`, `V` and `X` |
| **ESP-IDF, USB OTG** | | |
| `C` | 16 filters in turns | TinyUSB |
| `U` | none | the same |

`--buffer 48` tries another size in `V` and `W`. On your PC, that may be faster than 61.

## What makes ESP-IDF fast

Without these four changes, it would look much worse:

1. **The filter:** `woven()` in [main.c](esp_idf/main/main.c). esp-dsp is fastest when it only calculates every 16th sample, from aligned data. So 16 such filters take turns.
2. **The memory:** `part_t` in `main.c`. What a core filters is in a 64 KB block of SRAM of its own, apart from the program. With ordinary static arrays, the filter needed 88 instead of 63 cycles per sample in an earlier build. Even the one call of `C` and `D` has its data there.
3. **USB Serial/JTAG:** `send_pieces()` in [usb_serial.h](esp_idf/main/usb_serial.h). With a transmit buffer of 61 bytes, ESP-IDF's driver never sends a full packet. On our PC, a full one [makes the next one late](../../docs/USB_THROUGHPUT.md#esp-idfs-own-driver-with-one-setting).
4. **USB OTG:** [sdkconfig.otg](esp_idf/sdkconfig.otg). TinyUSB moves 8 KB at a time with DMA. With 12, 16 and 32 KB it stopped right after the start.

The other settings in [sdkconfig.defaults](esp_idf/sdkconfig.defaults) follow Espressif's guides for speed and size. If you know how to make it still faster, please [tell us](https://github.com/Keven-Crick/esp-metal/issues).

## What makes the filter of esp-metal fast

It works on eight results at once. Each instruction multiplies one sample by eight taps, adds the products to eight sums and loads the next eight taps. For that, it needs a table of the taps with 1,440 bytes for each core. The two tables are in different 64 KB blocks of memory, because in the same one the cores would wait for each other: `part_t` in [main.c](esp_metal/main.c). [How to use the filter in your own program](../../docs/TOOLKIT_GUIDE.md#9-vector-dsp-kernels-on-the-esp32-s3-dsppie_kernelsh-apppie_dsp_bench)

## What is computed

`verify.py` was written from this description and shares no code with the programs.

* **Input:** Sample `n`, counted from 0, belongs to block `b = n / 64`. Each block starts with the 32-bit number `s = (b + 1) * 0x9E3779B1`. Then, for each of its 64 samples: `s ^= s << 13`, `s ^= s >> 17`, `s ^= s << 5`, and the sample is the upper half of `s` as a signed 16-bit number. Before sample 0, everything is 0.
* **Filter:** `y[n] = (16384 + h[0] x[n] + h[1] x[n-1] + ... + h[63] x[n-63]) >> 15`. The 64 taps `h` are a low-pass at a tenth of the sample rate. They are in [workload.h](workload.h). Their sizes add up to less than 32,768, so each result fits into 16 bits.
* **Frame:** 2,068 bytes, little-endian. First come `FL64`, the number of the frame counted from 0, its kind, and the chip's cycle counter, with 4 bytes each. Then come 1,024 samples, and the CRC-32 of all that as in zlib. Kind 1 has samples. Kind 2 comes at the end, with text in the form `name=value` instead.
* **Time left:** esp-metal adds up the cycles in which a core only waits. With ESP-IDF, a task with the lowest priority on each core adds up the time that it gets.
* **Rate:** from the read that brings the first frame to the one that completes the last, on the clock of the PC.
