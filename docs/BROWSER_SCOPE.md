# A USB oscilloscope in your browser

Plug in a XIAO ESP32-S3, open a web page, and look at a signal. Nothing gets installed on the computer, and nothing is written to the board's flash.

![A test signal with one long pulse, marked by the page](images/browser-scope.png)

## Try it

You need a XIAO ESP32-S3, a USB cable that carries data, and Chrome or Edge on a computer.

1. Download this project and open `web/index.html`. It works from disk and without the internet.
2. Plug in the board, press **Try in RAM** and pick the board in the window that opens.
3. After a few seconds you see a test signal that the chip makes itself. One of its pulses is three times as long as the others, and the page marks it.
4. When you are done, press **Give the board back**. The board restarts with its own firmware.

## Look at your own signal

1. Connect the signal to **D0** (GPIO1) and its ground to **GND**.
2. Switch **Test signal** off.
3. Press **Single** for one snapshot, or **Repeat** for one after another.

**Keep the signal between 0 and 3.3 V.** A higher or a negative voltage can destroy the chip. Espressif specifies the ADC of the ESP32-S3 up to 3.1 V, so the top of a 3.3 V signal can be cut off at 4,095. To see all of it, put 1 kOhm between the signal and D0, and 2.2 kOhm between D0 and GND. That makes about 2.3 V out of 3.3 V.

**No signal at hand?** A classic ESP32 can make one, [with a known fault in it](../bench/README.md#a-signal-with-a-known-fault-from-another-board).

**To look closer,** press a marked pulse or drag across the plot. The cursor shows the time and the value below it. **Show all** brings the whole snapshot back.

**To catch a rare fault,** switch **Stop at an unusual pulse** on and press **Repeat**. The page stops at the first snapshot with a pulse that is clearly longer or shorter than usual. Between two snapshots the board does not measure, so this can miss one.

## What it measures

| | |
|---|---|
| Pins | One at a time: D0, D1, D3 to D5 or D8 to D10. D2 is left out, because it decides how the chip starts |
| Samples per second | 10,000 to 83,333. Above that, the chip [gives wrong values without an error](BENCH_RESULTS.md#what-happens-above-83333-samples-per-second), so it is refused. The timer only divides by whole numbers: ask for 48,000 and you get 48,076.9. The page shows and uses the real rate |
| Samples per snapshot | Up to 4,096. That is 82 ms at 50,000 per second and 0.41 s at 10,000 |
| Values | Raw 12-bit readings from 0 to 4,095, not volts |

* **Pulse widths:** the page measures how long the signal stays high and low. A pulse is marked if it differs from the usual width by more than a quarter and by at least 2 samples. Pulses that are cut off at the start or end of a snapshot do not count.
* **Fast signals:** anything above half the sample rate shows up as a slower signal that is not there. The board has no filter against that.
* **ADC bits (D11-D4)** are the upper eight bits of each value. They all come from the one pin, so this is no logic analyzer with eight inputs.
* **There is no trigger.** A snapshot starts when you press the button.

## Without gaps: `live_scope`

The page takes snapshots, and between two of them the board does not measure. `APP=live_scope` is a separate program that measures D0 without a gap and sends the samples to the computer meanwhile, up to 83,333 per second. It has no page yet. Like the scope, it can run from RAM and leave the flash alone:

```bash
make -C baremetal CHIP=s3 APP=live_scope TARGET=ram &&
  esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_s3_live_scope_ram.bin &&
  python3 -B baremetal/tests/live_report.py "$PORT" --quiet --seconds 60 --save recording
```

This records D0 for a minute into `recording/30_running.ebm1`. Then it provokes two kinds of loss on purpose and checks that they are noticed, and it prints a table. Without `--quiet` the chip makes its own test signal, and D0 has to be open.

* **If the computer falls behind,** the board holds up to 32,768 samples, which is 0.39 s at 83,333 per second. After that, new samples are lost in blocks of 512. The blocks have numbers, so you can see where some are missing, and the last record says how many.
* **What it did on a real board** is in the [bench results](BENCH_RESULTS.md#measuring-without-gaps-live_scope).
* **To control it from your own program,** send it single letters: `G` starts, `S` stops. Begin with `S` and throw away what arrives, in case a capture is still running. The full list is at the top of [live_scope_main.c](../baremetal/apps/live_scope_main.c).

## Measured and transferred

The page always says both, because they fail in different ways:

* **Measured** is about the board: how many samples it took, whether any are missing, and whether the memory transfer inside the chip reported an error.
* **Transferred** is about the way to the computer. The samples travel in blocks of 512, each with a number and a checksum. A missing or damaged block is noticed, and then nothing is shown.

## Save and open

**Save capture** writes two files: the samples exactly as the board sent them (`.ebm1`), and a small text file with the settings (`.json`). They contain no serial number, no address of the board and no time. **Open capture** shows them again, also without a board. You can check the samples without the page, too:

```bash
python3 -B host/bench.py verify capture.ebm1
```

## What happens to the board

The chip's own boot loader puts the scope program into its working memory (RAM) and starts it. Meanwhile the board's normal firmware does not run. The flash is not written. A reset or unplugging the board also ends the scope program.

The program is `APP=mcp_rpc`, the same one that [AI agents can use](TOOLKIT_GUIDE.md). It is built into the page, and you can build it yourself and compare the hash:

```bash
make -C baremetal CHIP=s3 APP=mcp_rpc TARGET=ram
```

**Other boards:** ESP32-C3 and classic ESP32 run the same scope program. Build it for your chip and load it under **Advanced**.

## How it was tested

On 2026-12-31, in Chrome 155 on Linux and with a real XIAO ESP32-S3. A [script](../tests/board_web.mjs) pressed the page's own buttons and checked what the page showed. It ran three times, twice with the scope program before and once with the current one, and took 3.4 to 4.0 seconds. The results were the same each time:

* **Try in RAM:** the test signal went from 0 to 4,095. The page found its one long pulse, 75 samples from sample 2,000 on, and marked nothing else.
* **Save and open:** `host/bench.py` accepted the saved file, and opening it gave the same picture.
* **Give the board back:** its own firmware ran again. The whole flash was read before and after, and not one byte had changed.

The version before differs only in the built-in program and in one hint. It also loaded programs into the RAM of an ESP32-C3, a classic ESP32 and a XIAO ESP32-C5. Under **Advanced**, it wrote a program to the flash of the S3 and of the classic ESP32. Both programs started from there and measured the test signal correctly.

**Not tested:** Edge, Windows and macOS, Chrome's own window for choosing the port (the script uses a stored permission), and giving the board back after you had to hold BOOT to start. No signal from outside was connected yet, only the chip's own test signal.

## If something goes wrong

* **You do not trust the values:** leave D0 open and switch **Test signal** on. It has to go from about 0 to about 4,095, with one long pulse of 75 samples. If it does, the pin, the ADC and the sample rate work. It says nothing about volts.
* **The board is not in the list:** try another cable. Many only carry power.
* **The port does not open:** close other programs that use it, for example a serial monitor. On Linux your user also needs permission. Run `sudo usermod -aG dialout "$USER"` once, then log out and in again.
* **The board is still not in the list, or the page does not find the chip:** hold BOOT, tap RESET, release BOOT, and try again. When you are done, unplug the board once, so that its own firmware starts.
