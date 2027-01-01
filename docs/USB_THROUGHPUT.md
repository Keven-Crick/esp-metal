# Choosing a sample transport

## Lossless capture on the ESP32-S3

**On our main test setup, an ESP32-S3 delivers 455,000 raw or 819,000 compressed samples per second, up from 98,000 and 172,000.** These are signed 16-bit samples from the chip's memory, not a live signal. The clock runs until the PC has taken the last byte, encoding and checksums included.

* **How long:** a capture of 524,288 samples takes 1.15 s raw and 0.64 s compressed. The longest ones, with 4,194,304 samples, held the rate within 0.3% for 9.2 s and 5.1 s.
* **On a second setup** it was 306,000 and 650,000, up from 260,000 and 540,000. There the PC, the board and its input signal were different, and a USB hub was in between, so this does not show what a hub costs.

**Nothing can get lost without notice.** Every frame of 512 samples has a sequence number and a CRC-32C, and the last record gives the number of samples, frames and dropped frames. In three runs with 44 captures each, the PC decoded all 44 million samples exactly. In each run, one more capture left a frame out on purpose, and the PC rejected it.

```c
#include "capture_stream.h"

static i16 x[512] __attribute__((aligned(16)));
ebm_capture_t c;

ebm_capture_start(&c);
while (fill(x)) /* your samples */
    if (!ebm_capture_send(&c, EBM_DELTA_RICE, 1u, x, 512u)) break;
ebm_capture_finish(&c, 1);
```

The [stream format](#wire-contract) has not changed. On the PC, save the bytes from the first `EBM1` on and check them with `python3 -B host/bench.py verify capture.ebm`. The driver takes 2 KB of code and 6.4 KB of RAM.

**What limits it now is how often the PC collects data.** The port holds a single packet. On setup A the PC fetches one 15 times per millisecond, which is at most 945 KB/s. Raw capture reaches 99% of that and compressed capture 87 to 88%. On setup B it was about 10 times per millisecond, and loading packets faster did not change that. The chip's own work, encoding and checksums, is only 0.23 of the 3.6 ms that 2,048 compressed samples take. Going faster needs a different link.

### What each change brings

* **Setup A:** a XIAO ESP32-S3, plugged straight into a Linux PC with an AMD 500 series USB controller. One RAM run and two flash boots after a hard reset, with the current images.
* **Setup B:** a Hosyond ES3C35P, also an ESP32-S3, behind a USB 2 hub on a Linux laptop with an Intel controller. One RAM run with the build before, which encodes and sends with the same code.

**Compare the rows of one setup, not A with B.** PC, USB controller, board, input signal and hub all differ. Nobody has yet measured the same board on the same PC with and without a hub.

Thousands of samples per second, over 524,288 samples of mixed data in frames of 512:

| Send path | A, raw | A, compressed | B, raw | B, compressed |
|---|---:|---:|---:|---:|
| Before: `put()` and a bitwise CRC-32C | 98 | 172-174 | 260 | 540 |
| Buffered USB writes only | 338-341 | 584-585 | 287 | 588 |
| Table CRC-32C only | 99 | 182-183 | 289 | 597 |
| Both | 455 | 585 | 307 | 628 |
| Both and the new encoder: `ebm_capture_send` | 455 | 819-821 | 306 | 650 |

Milliseconds to deliver a single frame of 512 samples, median and (worst):

| Send path | A, raw | A, compressed | B, raw | B, compressed |
|---|---:|---:|---:|---:|
| Before | 4.81 (6.55) | 1.35 (9.34) | 2.00 (2.15) | 0.45 (2.80) |
| `ebm_capture_send` | 1.34 (1.71) | 0.77 (1.83) | 1.67 (1.86) | 0.39 (3.26) |

The ADC input of board B barely moved, so its samples compress better than those of board A.

**Why the old path was slow:** it was late. The PC of setup A asks for a packet every 60 us, and most of that time the previous one is still on the wire. That leaves less than 15 us to load the next. `put()` needs 21 us, so it missed every request, and after a miss the PC can stay away for half a millisecond. `ebm_usb_write` needs 4 us. The table CRC gains almost nothing alone. Once the packets are on time, it adds 33 to 35% for raw data. For compressed data only the new encoder helps then, by 40%. The PC of setup B keeps asking about every 50 us, so being late costs much less there.

An interrupt that sends while the CPU encodes could add at most 1% raw and 15% compressed. It is not included.

### In an Arduino or ESP-IDF program

An SDK program falls into the same trap: a full packet of 64 bytes makes the next one late. So `ebm_jtag_send()` now fills a packet only up to 63 bytes. **That single byte makes it 2.5 to 3.2 times as fast.** The Arduino program [bench_esp32s3](../examples/bench_esp32s3/) sent samples from memory in both ways, from a XIAO ESP32-S3 to the PC of setup A:

| Samples | 64 bytes per packet | 63 bytes per packet | Faster |
|---|---:|---:|---:|
| Raw | 128,000 per second, 259 KB/s | 409,000 per second, 829 KB/s | 3.2x |
| Compressed | 307,000 per second, 245 KB/s | 764,000 per second, 610 KB/s | 2.5x |

Each figure is from three captures of 5 s that agree within 0.1%. Every frame was checked. The rest of the program was the same.

### ESP-IDF's own driver, with one setting

**A transmit buffer of 61 bytes makes ESP-IDF's driver 3.6 times as fast on the PC of setup A,** without any change to the driver. Its interrupt takes up to 64 bytes out of that buffer at once. If only 61 fit in, it can never send a full packet.

```c
usb_serial_jtag_driver_config_t config = { .tx_buffer_size = 61, .rx_buffer_size = 256 };
usb_serial_jtag_driver_install(&config);

/* In a task that does nothing else. Every piece has 61 bytes, also where one record ends and the next begins. */
usb_serial_jtag_write_bytes(piece, 61, portMAX_DELAY);
```

On a XIAO ESP32-S3, with a development version of ESP-IDF v6.2 (commit `25fe69f9`). Four recordings of 60 s for each way, two of them with a filter on the other core, and every byte checked:

| Way to send | KB per second | Time left on the core that sends |
|---|---:|---:|
| Its driver, transmit buffer of 33 KB | 256 | 94% |
| Its driver, transmit buffer of 61 bytes | 915 | 52% |
| An interrupt of your own, 63 bytes per packet | 944 | 91% |

* **The code is in this repository:** `send_pieces()` in [usb_serial.h](../examples/bench_fir64_usb/esp_idf/main/usb_serial.h), with [the steps to run it yourself](../examples/bench_fir64_usb/).
* **Every write has to be as long as the buffer.** After a shorter one, all later pieces lie around its end and take two packets each. In our first try, that halved the speed.
* **It costs CPU time,** because the task wakes up for every packet.
* **Why not 63:** the driver loads its bytes more slowly than `ebm_usb_write()`, so the packets were often late. Of 11 sizes from 40 to 63, 61 was the fastest.
* **We have only tried this on one PC.** Where [full packets cost nothing](#is-63-bytes-ever-slower), it cannot gain anything.

### Is 63 bytes ever slower?

**Slightly, by about the missing byte, in the cases that we have tested.** One byte less in 64 costs 1.6% if the PC takes the same number of packets either way. Two results fit that: those of an ESP32-C3, and those of an ESP32-C5 when the PC took its packets at a high rate. At its usual, lower rate, the C5 lost nothing. Both boards sent the same data with both sizes, in turns, from RAM, and the PC checked every byte:

| Board and connection | 64 bytes per packet | 63 bytes per packet |
|---|---:|---:|
| XIAO ESP32-S3, AMD 500 series controller (setup A, raw samples from the table above) | 259 KB/s | 829 KB/s |
| ESP32-C3 at 160 MHz, straight on an AMD Matisse controller | 1,024 KB/s | 1,008 KB/s |
| XIAO ESP32-C5 at 240 MHz, behind the USB hub of setup B, when the PC took more than 12.5 packets per millisecond | 891 KB/s | 876 KB/s |
| The same board, when the PC took fewer than 10, which was most of the time | 609 KB/s | 612 KB/s |

**So use 63 bytes, unless you know the PC.** On setup A it saves two thirds of the time. On the other two connections, its cost fits the missing byte. Other PCs and hubs may differ.

* **C3:** three runs of 2 MB with each size, which agree within 0.1%. The PC took 16 packets per millisecond in both cases.
* **C5:** the rate jumped between a few levels by itself, with both sizes. Probably other boards on the hub were sending at times, but nobody recorded that. So short runs of 64,512 bytes took turns, and only neighbours were compared, 300 pairs in all:
  * **In 13 pairs the PC took more than 12.5 packets per millisecond with both sizes.** There, 63 bytes carried 1.4% less on average, with a standard error of 0.9. Single pairs went from 8.4% less to 2.9% more, and 6 of the 13 lost more than 1.6%. These pairs were picked by their rate, so they don't show what caused it.
  * **Over all 300 pairs,** 63 bytes carried 1.9% more, with a standard error of 0.4.
* **Loading a packet** takes the C3 4.9 us and the C5 6.5 us, from "the port is free" to "the packet is complete". On setup A that would be in time after a packet of 63 bytes and too late after a full one, which leaves 3.4 us.
* **How late is too late?** Another program on a XIAO ESP32-S3 loaded its packets of 63 bytes late on purpose, on the same kind of controller as setup A. Up to 9.1 us cost nothing. At 10.1 us single packets were late, and at 12.1 us it was as slow as with full packets.

```bash
make -C baremetal CHIP=c3 TARGET=ram APP=starter MAIN=../bench/firmware/usb_packet_size_main.c OUT=/tmp/usb
python3 -B bench/run_image.py BOARD.json /tmp/usb/ebm_c3_starter_ram.bin --out /tmp/usb/run --name c3 --stream --timeout 180
python3 -B bench/usb_packet_size.py /tmp/usb/run/c3.ram.raw
```

For the C5 it is `CHIP=c5 APP=bringup`, and for the S3 `CHIP=s3 APP=starter`. The first lines of the program say how to build it for short runs.

### Where the time goes

Milliseconds for 2,048 samples, one frame of each test signal, on setup A:

| Stage | Compressed, before | After | Raw, before | After |
|---|---:|---:|---:|---:|
| Prediction | 0.037 | 0.022 | - | - |
| Choosing k | 0.040 | 0.003 | - | - |
| Bit writing | 0.461 | 0.150 | - | - |
| CRC-32C | 0.619 | 0.059 | 0.856 | 0.080 |
| USB: loading packets, waiting for the PC | 17.49-17.51 | 3.40 | 19.09-19.13 | 4.43 |
| **Total** | **18.64-18.67** | **3.64** | **19.94-19.98** | **4.51** |

The encoder went from 63.0 to 20.5 cycles per sample and still writes the same bytes. That matters little on this port, but it leaves room for a faster link.

### By kind of data

Thousands of samples per second on setup A:

| Samples | Bytes per sample, compressed | Raw, before -> after | Compressed, before -> after |
|---|---:|---:|---:|
| ADC, one step | 0.27 | 82 -> 454 | 512-529 -> 2,537 |
| ADC, 41 ms | 0.52-0.53 | 94 -> 455 | 407-418 -> 1,631 |
| Smooth I/Q | 1.74 | 114 -> 455 | 128 -> 511 |
| Square wave | 1.62 | 114 -> 455 | 134 -> 550 |
| Jumps between -32,768 and 32,767 | 2.33 | 109-110 -> 454-455 | 52 -> 341 |

The chip records the ADC samples at the start of each run and then sends them repeatedly.

### Limits

* **The rate depends on what the board is connected to.** Lossless capture has only been measured on these two setups, and packet sizes on [two more connections](#is-63-bytes-ever-slower). All of them ran Linux.
* **Sending blocks the CPU,** because it waits for the port. Fill the next block by DMA or on the other core.
* **Checking compressed data is slower than sending it.** `ebm_stream.py` decodes about 600,000 compressed samples per second on the PC of setup A, and about 3 million raw ones. Record first, then check.
* **The best frame size for compressed data depends on the setup.** On A it was 512 samples. Encoding 1,024 takes longer than the 60 us between two packets, and on ADC data the rate fell from 1,631,000 to between 1,030,000 and 1,043,000 samples per second. On B it was the other way round: 2,632,000 with 1,024 samples against 2,075,000 with 512. Try both.
* **Send data raw if it does not compress.** Samples that jump between -32,768 and 32,767 run at 454,000 per second raw and at 341,000 compressed.
* **If the PC stops reading,** `ebm_capture_send` waits up to 10 s and then returns 0. With the PC program frozen for 5 s, every sample still arrived. The old path lost 24 bytes in the same test and did not report it. If a live source outruns your buffer in the meantime, count what you skip in `dropped` and `samples`, and the PC rejects the capture.
* **Damage is noticed.** A capture with one frame left out on purpose was rejected (`sequence expected 5 got 6`), and so were copies with a frame removed, a bit flipped or the end cut off.
* **The older figures** in the [bench results](BENCH_RESULTS.md#accelerator-suite-accel_suite-l3-and-l4), 8.1-8.4 ms raw and 6.4-6.7 ms compressed for 2,048 samples, come from the PC of setup B. They leave out encoding, which took another 0.55 ms.

### Repeat the measurement

```bash
make -C baremetal CHIP=s3 APP=capture_stream TARGET=ram
```

When it prints `Send G to start`, send one ASCII `G` and save everything up to the line that begins with `DONE=`, about 23 MB. This decodes and checks every capture in it and prints the tables above:

```bash
python3 -B baremetal/tests/capture_report.py RUN.raw
```

Setup A ran the images `aae812ce...` (flash) and `1959540e...` (RAM) from the [list of hashes](PROVENANCE.md#current-image-sha-256-hashes).

## Over the other USB controller (`otg_stream`)

The ESP32-S3 has a second USB controller, USB-OTG. It shares the two USB pins with the serial port, so only one of them can work at a time. `APP=otg_stream` switches over, sends a capture and switches back.

**A XIAO ESP32-S3 on the PC of setup A sent 1,024 KB per second.** 5 of 5 captures arrived complete, with every checksum right:

| Samples | Captures | Samples per second | Data |
|---|---|---:|---:|
| Raw | one of 1 s, two of 10 s | 505,000 | 21.6 MB |
| Compressed | two of 10 s | 1,831,000 | 20.5 MB |

* **The samples come from memory,** so this is the speed of the connection, not of a measurement. They are made to compress about as well as readings of a 12-bit ADC. The tests over the serial port use other data, so only the raw figures can be compared: 505,000 here and 455,000 there.
* **The PC sets this rate, not the chip.** 1,024 KB per second is 16 packets of 64 bytes per millisecond, and at most 19 fit. Per capture, the PC had to wait for the chip only once or twice.
* **The serial port is gone meanwhile.** It was back 0.7 to 0.8 s after each capture, with the chip in its ROM loader. If the program hangs, a watchdog restarts the board after about 20 seconds. That has only been tested with a simulated chip.
* **It only runs from RAM.** A reset removes it, so it cannot lock you out of the board.

```bash
make -C baremetal CHIP=s3 APP=otg_stream TARGET=ram
esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_s3_otg_stream_ram.bin
python3 -B host/otg_capture.py --codec rice --seconds 10 -o capture.ebm
```

The PC program is for Linux. It needs access to the USB device and tells you how to give it. Close every program that has the serial port open first.

## Planning figures for the other paths

Assumptions, not measurements. They leave out waiting times like the ones above.

|Path|Budget|What limits it|
|---|---|---|
|UART 115.2 kbps|11,520 bytes/s at 8N1|Two framing bits per byte|
|ESP-IDF CDC-ACM/TinyUSB|~1-2 Mbps example application budget|Writes, buffers and scheduling; not a CDC ceiling|
|C6/C3/C5/H2 USB-Serial/JTAG|64-byte full-speed bulk packets|Fixed controller, shared service time, host polling and short writes|
|P4 high-speed bulk DMA|480 Mbps signaling, 512 bytes/packet|Requires high-speed negotiation, DMA-visible memory and queued transfers; not 480 Mbps of samples|

## Integration and safe stop

The S3 configuration descriptor assumes a board-owned device descriptor, enumeration on EP0 and configured bulk EP1 IN/OUT. Supply ordered 32-bit MMIO callbacks with byte offsets from the DWC2 base. Use slave FIFO mode, dedicated TX FIFO 1 and one serialized owner. Retry a zero IN result after checking endpoint state. Dispatch OUT data from popped receive status, then rearm after completion. This is a FIFO packetizer, not a DMA engine.

For Serial/JTAG, implement the packet callback with FIFO space reservation, direct writes and a packet commit. Return 1 only on full acceptance. Retry from the returned byte count. For P4, map the software scatter-gather plan to board DMA, combining fragments within a packet if required. Check addressability and alignment, clean caches before submission and keep buffers pinned to completion. Discard the entire plan on zero return. No code here brings up clocks or a PHY.

**Keep USB attached.** Never tear down serial, switch the shared PHY, disable pads, change pull-ups or reset the bus with a host handle open (including Linux `/dev/ttyACM*`). Stop admission, finish queued frames, send the close record and soft-flush the short tail. Wait for completion, then let the host finish reading and close. Use a zero-length packet only when required by the host transfer contract. On timeout mark the capture incomplete. Quiesce only the affected data endpoint, wait for outstanding ownership to return, then clear its software queue and rearm if supported. Never use disconnect as recovery. The APIs provide no PHY control.

## Wire contract

All integers are little-endian. The 28-byte header is `EBM1`, version byte 1, flags byte (close 1, clipped 2, interleaved IQ 4), codec byte, reserved zero, u64 seq_id, u32 sample_count, u32 payload bytes and u32 CRC-32C. Castagnoli reflected polynomial 0x82f63b78, initial and final XOR 0xffffffff, covers bytes 0..23 then payload, not the CRC field. Counts are scalar components, two per IQ pair. Limit 65536 components and 262144 payload bytes per frame.

Zero-initialize one producer. Call `ebm_begin` before queue admission, including for a frame that will be dropped. Encode at offset 28, propagate clipping to the overflow flag, then call `ebm_frame`. Call `ebm_commit` once with actual whole-frame acceptance. A partial transmission invalidates the stream. Finish with `ebm_close` after draining. Close uses flags 1, codec and count zero, next sequence number and 25 payload bytes: u64 total_producer_samples, total_emitted_frames and total_dropped_frames, then u8 finalized_ok. Totals exclude close. The verifier requires contiguous IDs from zero, exact producer totals, no drops, success byte 1 and EOF. It cannot detect losses before producer accounting. CRC detects errors, not forgery.

0 RAW stores signed 16-bit containers. Sign extend signed inputs; zero extend unsigned 12-bit ADC. 1 DELTA_RICE predicts from the preceding value of the same lane, starting at zero per frame. Map d to 2d if nonnegative, otherwise -2d-1. For each group of up to 32 components write five bits of k (floor log2 of mean mapped value, minimum zero), then for each mapped value write quotient zeros, one and k remainder bits. Bits are low first with zero padding at frame end. 2 PACK4_IQ packs signed I low, Q high. Exact only in [-8,7]; clipping invalidates lossless capture. Aligned 16-byte input enables grouped C prediction. On zero-SDK ESP32-S3 builds, `ebm_rice_encode` writes the same bytes [about three times faster](#where-the-time-goes).

## What compression buys

Synthetic payloads, bytes before/after Rice, relative to **16-bit containers**, not tightly packed ADC or native 8-bit bytes:

|Vector|Raw|Rice|Raw/Rice|
|---|---:|---:|---:|
|8-bit sine IQ|2052|864|2.38|
|Chirp IQ|2052|2171|0.95|
|12-tone LTE-like IQ (not a modem)|2052|1907|1.08|
|Noise IQ|2052|2190|0.94|
|Rail transitions IQ|2052|2329|0.88|
|12-bit SAR ramped sine|2050|1008|2.03|

Choose RAW if Rice expands. In-range PACK4 uses 513 bytes instead of 2052. At 8 Mbps payload budget the SAR example carries about 989,000 components/s (1025 per 1036 framed bytes), ignoring the one-time close and assuming encoding keeps up. Run `python3 host/ebm_stream.py` for synthetic host verification or pass a finite capture filename. This times reading and decoding, not USB. For a board measurement divide verified samples by elapsed acquisition time including drain; report failed closes separately.
