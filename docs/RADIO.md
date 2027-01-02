<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# One receiver for three chips

Keven Crick. `baremetal/radio/ebm_radio.h` turns the radio of an ESP32-S3, ESP32-C6 or ESP32-C5 into a receiver that delivers raw samples. The same calls work on all three, without Espressif's SDK and without its radio library.

**It only receives.** There is no call that could transmit, and every tuning and every recording reads the switches of the transmitter back. These are checks inside the chip, not a measurement of its spectrum. Read [DISCLAIMER.md](../DISCLAIMER.md) before you connect an antenna.

| Chip | Range | Highest tier | What came in |
|---|---|---|---|
| ESP32-S3 | 2250 to 2780 MHz | 4 | Beacons of Wi-Fi access points at 2412 and 2437 MHz and Bluetooth at 2402 and 2480 MHz, with the right checksum |
| | 1842 to 2250 MHz | 2 | Harmonics of the board's own crystal at 1880, 1920, 2000 and 2240 MHz |
| ESP32-C6 | 2150 to 2930 MHz | 4 | Bluetooth at 2402, 2426 and 2480 MHz, beacons of Wi-Fi access points at 2412 and 2437 MHz and an LTE cell at 2172.5 MHz, with the right checksum |
| | 1780 to 2150 MHz | 4 | LTE cells at 2120, 2135 and 2147.5 MHz, with the right checksum |
| | 358 to 488, 717 to 977, 1075 to 1465, 2930 to 3418 and 5372 to 7325 MHz | 2 | Harmonics of the board's own crystal at 400, 800, 1200, 3040 and 5760 MHz. These ranges are [much weaker](#how-it-works) |
| | 4883 to 5372 MHz | 1 | Nothing yet |
| ESP32-C5 | 2096 to 2826 MHz | 4 | LTE cells at 2120, 2147.5, 2172.5 and 2355 MHz, with the right checksum |
| | 4730 to 6364 MHz | 3 | Two Wi-Fi access points, with the same driver in [another program](C5_RADIO.md). Through this interface only a harmonic of the crystal so far, at 5280 MHz |

The tiers are those of [RF_EVIDENCE.md](RF_EVIDENCE.md): 1 the PLL locks, 2 the receiver responds, 3 an outside signal is confirmed, 4 it is decoded, 5 the sensitivity is measured. All results are from two boards with an ESP32-S3 and one each with an ESP32-C6 and an ESP32-C5, from 1 and 2 January 2027.

## In a program

```c
#include "ebm_radio.h"

static ebm_radio_t r;              /* all zero is a valid setting */
static u8 iq[4096];

void listen(void)
{
    ebm_radio_block_t block;
    if (ebm_radio_open(&r) != EBM_RADIO_OK) return;
    if (ebm_radio_tune(&r, 2437000000ull, 0) == EBM_RADIO_OK && ebm_radio_stream_start(&r, 250000u, 8u) == EBM_RADIO_OK) {
        const int bytes = ebm_radio_stream_read(&r, iq, sizeof iq, 20000u, &block); /* I, Q, I, Q, a byte each */
        if (bytes > 0) use(iq, (u32)bytes, block.first, block.lost);
    }
    (void)ebm_radio_close(&r);
}
```

| | ESP32-S3 and ESP32-C6 | ESP32-C5 |
|---|---|---|
| **Stream** | 250 kS/s with 8 bits each for I and Q, or 500 kS/s with 4. It goes on for as long as the program comes back within 200 us | 250 kS/s with 8 bits, 480 kS/s with 4 or 1.92 MS/s with 1. Each call is a block of its own, as long as the memory. Between two calls, samples are missing |
| **Burst** | 16, 8 or 5.33 MS/s with 4 bits each for I and Q, until the memory is full. A sample is one byte then, so 154 KiB hold 157,696 samples, which is 9.856 ms at 16 MS/s. On an ESP32-S3, the 8 MiB of an octal PSRAM hold 8,388,608 samples: 0.52 s at 16 MS/s or 1.57 s at 5.33. With 10 bits each for I and Q, a sample is four bytes. That goes up to 80 MS/s, above 16 with at most 16,384 samples | None |
| **Time** | Each block says when its first sample was taken, to 1/16 us | The same, to 1/240 us |
| **Missing samples** | Counted exactly. A block has none inside | The same |
| **Takes** | 128 KiB of memory for the ring. During a stream, an ESP32-S3 needs 66% of its CPU at the tightest moment, and an ESP32-C6 nearly all of it | The whole CPU during a block. `service()` gets 20 to 100 cycles at a time |

The comments in [ebm_radio.h](../baremetal/radio/ebm_radio.h) are the reference. `ebm_radio_caps()` tells a program what its chip can do, and how far each range has been tested.

## On a board

Three programs in `bench/firmware` check a board. They run only from RAM, so its own firmware stays as it is. The command that builds each one is at its top.

| Program | What it shows |
|---|---|
| `radio_bringup_main.c` | ESP32-S3 and C6: does the PLL lock, and is a harmonic of the crystal where it has to be? No antenna needed |
| `radio_samples_main.c` | ESP32-S3 and C6: all streams and bursts, Wi-Fi beacons, LTE, Bluetooth |
| `radio_c5_main.c` | ESP32-C5: all three formats, and LTE |

```sh
python3 -B bench/radio_samples.py RUN.raw    # what the last two have sent
```

It checks each recording and decodes what is meant for everybody: Wi-Fi beacons, Bluetooth advertising, and the broadcast channel of LTE. It needs NumPy and SciPy.

**A recording gives away where it was made,** because public maps say where cells and Wi-Fi access points stand. So the report shows no addresses and no network names, and calls cells and access points only `LTE 1` or `AP 1`. With `--local-ids` it also says on stderr which ones they are. Keep that to yourself, and the recordings too: anybody can decode them again.

**How it knows that no sample is missing:** PLL and samples come from the same crystal, and one of its harmonics is in the recording. So that line has to turn by the same angle from each sample to the next. The driver has a check of its own: 1,300 times in a second, the ESP32-S3 and C6 compare how far the samples have come with the clock.

## What was measured

Every run was only from RAM, and no test program wrote to the flash. On the ESP32-C6, one entry in it was new afterwards: the calibration that its own firmware saves when it starts. [Images and numbers of each run](BENCH_RESULTS.md#one-receiver-for-three-chips-l3).

### ESP32-S3

Two XIAO ESP32-S3, both with chip revision 0.2. The first one ran often, the second once, with the last images. Without a note, a result holds for both.

* **Tuning:** the PLL locked for all 93 frequencies from 1850 to 2770 MHz, 10 MHz apart, in each of the last five runs. In a test of its own, it locked in all of 3,697 tries on each board, and still held 5 ms later. In the first seconds after switching on, the right setting of the oscillator was up to 8 steps away from the usual one on the second board. The driver looks for it after each tuning, so that does no harm.
* **Crystal:** its line was in the right place for 9 of 9 PLL frequencies at 1920, 2000, 2240, 2440 and 2680 MHz in each of nine runs, 17 to 31 dB above its surroundings. At 1880 MHz it is weaker on the first board: all nine in two of its eight runs, seven or eight in two, and at most one in the other four. On the second board it was all nine.
* **Other products of the mixer** respond to the crystal as well: always 9 of 9 at 800 MHz, 5 to 9 at 5760 and 0 to 8 at 1200. At 400, 3000, 3040 and 4800 MHz it was none or one of 9. The driver doesn't offer these ranges on this chip, because nobody has received anything from outside there.
* **Raw samples:** 10 s at 16 MS/s without a gap, across 13,020 changes of the memory bank, in each of nine runs.
* **Streams:** 1,339 of 1,339 frames at both rates in 6 s, in each of seven runs. In 13 of these 14 streams, the line's phase stepped by 13 degrees at most, where a missing sample would be 72 or 36.
* **Once the phase stepped by 44 degrees** and stayed there. Two weaker lines in the same recording hardly moved at that moment. No number of missing or doubled samples below 800 explains all three, and more of them would have shown at the changes of the memory bank. So the samples were whole, and the line itself had changed: 2240 MHz is not only a harmonic of the crystal but also of the chip's own 80 MHz, so a part of it depends on what the chip is doing. Since then the driver also compares the samples with the clock.
* **Into PSRAM:** 8,388,608 samples in one piece at 5.33, 8 and 16 MS/s, in each of four runs. I and Q have 4 bits each, so a sample is one byte, and they fill the 8 MiB exactly. That takes 1.57, 1.05 and 0.52 s. At 16 MS/s, 31% of the CPU was still free.
* **Bursts:** all six formats were whole. At 16 MS/s and below they began exactly at the requested sample, at 40 and 80 MS/s an eighth of a microsecond later.
* **Wi-Fi:** in each of seven runs, 7 to 16 beacons of the same two access points within 3 s at 2437 MHz. Each beacon carries the clock of its access point. In the last six of these runs, that clock and the board's differed by 10 us at most from one beacon to the next.
* **Bluetooth,** only on the first board: 10 packets with the right checksum in one run, at 2402 and 2480 MHz, and 3 in the next, at 2402 MHz. At 2426 MHz none was right. The second board found 3 packets, and none of them was right.
* **Next to an access point,** tuning could leave the receiver deaf. After each change of frequency or gain, the driver looks for the setting that takes the receiver's own constant part away, and a strong signal in the middle of that search spoiled it: at 2441 MHz in 17 of 1,000 cases on the first board. Now the driver checks the result and searches again if it has to. That was necessary in 70 of 1,000 cases, and afterwards the receiver was never deaf.
* **No LTE** on either board, although they recorded ten carriers for 1.6 s each, and the ESP32-C5 has read four of them. Nobody knows whether these boards have an antenna.
* **Filters:** calculated, and tested on a PC. Signals beside the band are at least 39 dB down at 250 kS/s and 34 dB at 500, but only 31 and 26 dB if they are 4 or 8 MHz away.

### ESP32-C6

One XIAO ESP32-C6, chip revision 0.1, with an antenna at its U.FL socket. It ran twice, on 1 and 2 January.

* **Streams:** in the second run, all 15 were whole: 1,339 of 1,339 frames in 6 s each. The line's phase stepped by 1.1 degrees at most, where a missing sample would be 72 or 36. In the first run, the CPU could not keep up, and 18 to 24% of the samples were missing. All of them were counted. Since then the filters are faster.
* **The CPU has little time left.** A bank of the memory lasts 768 us. At the tightest moment, 40 us of that were free at 500 kS/s, and 3 us at 250. That includes the checksum and the USB transfer of the test program. If the CPU comes later than planned, up to 190 us do no harm.
* **Tuning:** the PLL locked for all 37 frequencies from 2150 to 2870 MHz, 20 MHz apart, in each of three passes per run. It runs one step of 114 Hz above its word, and the driver allows for that.
* **Crystal:** its line was in the right place for 9 of 9 PLL frequencies at 1880, 1920, 2000, 2240 and 2920 MHz in both runs, 23 to 40 dB above its surroundings. At 2440 MHz it was 9 of 9 in the first run and only 3 of 9 in the second. There, an access point covered it: at 2437 MHz, 28 times as much power came in as the receiver's own noise has, and 13 times in the first run.
* **Other products of the mixer** respond to the crystal as well: 9 of 9 at 800, 1200, 3040 and 5760 MHz, and none at 760, 3000, 5120 and 5200. At 400 MHz it was 9 of 9 in the first run and 2 of 9 in the second. For that, the PLL runs at 2418 MHz, in the middle of the Wi-Fi channels.
* **Raw samples:** 10 s at 16 MS/s without a gap, across 13,020 changes of the memory bank, in both runs.
* **Bursts:** all seven formats were whole. At 16 MS/s and below they began exactly at the requested sample, above that a quarter of a microsecond later at most.
* **Bluetooth:** 22 packets in the second run, on all three channels where devices announce themselves. All of them had the right checksum. In the first run it was 16.
* **Wi-Fi:** 19 beacons in the second run, 16 of them from two access points at 2437 MHz. In the first run it was one.
* **LTE:** four cells, at 2120, 2135, 2147.5 and 2172.5 MHz, each from a stream of 6 s. The ESP32-C5 has read three of them as well. They agree on the error of the board's crystal to 0.06 ppm. In the first run it was two of them, and with the antenna disconnected none.
* **Antenna:** between 1937 and 2190 MHz, where mobile networks send, more came in with the antenna than without it in 42 to 50 of 50 pairs, in both runs.
* **Next to an access point,** the receiver heard something after each of 40 searches for its constant part. The driver had to begin 6 of its searches again.

### ESP32-C5

One XIAO ESP32-C5, chip revision 1.0, with the antenna that came with it.

* **Blocks:** all 44 were whole, in each of the last two runs. At the tightest moment, 6 to 11 CPU cycles were left with the longest `service()` that the driver allows. In the first run there was no time to spare at 480 kS/s. That is fixed.
* **No sample missing inside:** the line's phase stepped by 4 degrees at most, where one sample would be 38 to 72.
* **Between two blocks,** the line goes on as if it had turned all the time, to 2 degrees. So the number of missing samples is right.
* **LTE:** 0.4 s with 1 bit were enough for a cell at 2120 and 2147.5 MHz in each of three runs, and at 2172.5 and 2355 MHz in two of them. On 1 January these were four cells. On 2 January it was three, and only one of them was the same as the day before. In each run, all of them agreed on the error of the board's crystal to 0.06 ppm. On 1 January, their frame numbers also matched the board's time stamps to 32 us, although it had tuned to another frequency in between.

### What nobody has measured

* Whether these images really send nothing, with a receiver that is known to hear the board. What [a second board beside it](#how-the-transmitter-is-kept-off) found can't show that.
* The sensitivity. That needs a calibrated source and a cable.
* More than one board with an ESP32-C6 or an ESP32-C5.
* A stream through the unified `ebm_radio` API that lasts longer than 6 s (the separate ESP32-C5 live-receiver program `APP=live_sdr` recorded up to 59 s without a gap: see [C5_RADIO.md](C5_RADIO.md#on-the-board)).

## How it works

**ESP32-S3 and ESP32-C6** have a unit that writes the raw values of the converter into memory, 16 million times per second. The driver lets it go round in a ring of 64 KiB and changes the bank every 0.77 ms, so the unit fills one while the CPU reads the other. On the CPU, filters reduce the rate. They handle I and Q in one word, because there is time for only 10 to 15 cycles per sample. That has a price: in a stream, all signals within about 8 MHz of the oscillator together may only reach half the range of the converter. Beyond that the stream is wrong, and `clipped` says so. Less gain helps.

**The ESP32-C5** has no such unit that we know of. But its hardware adds up I and Q, and the sums can be read while they grow. So a sample is the difference between two looks, and the CPU has to look at the right time. [More about that](C5_RADIO.md#how-it-works).

**One PLL, many frequencies:** the mixers of the ESP32-S3 and C6 respond at several sixths of the PLL frequency at once. At 6/6 they are most sensitive. With a divider behind the PLL, 5/6 opens the range below. Others are weaker, and what the main one hears comes in at the same time. On the ESP32-C6, the driver offers them from 358 to 488, 717 to 977 and 1075 to 1465 MHz, and above 2930 MHz. `ebm_radio_tune()` picks the best product for a frequency and says in `flags` which kind it is.

## How the transmitter is kept off

* **Switching it off is the first thing that the driver does,** most of it before the analog part of the radio has power. It never touches what would start it, and refuses writes to those registers.
* **Nine conditions** on the ESP32-S3 and C6: its path, its clock, both power groups and the baseband's, the power amplifier, the test tones and the supply of its trim registers are off, and no frame can be sent. They are read back before and after every tuning and recording. Only the last one can't be read on the ESP32-S3. There it rests on the next point.
* **`baremetal/tools/radio_tx_audit.py` looks at the finished image** and lists every register that it can write. On the ESP32-C6 none belongs to a Wi-Fi, Bluetooth or 802.15.4 MAC, and without them no frame can be sent. On the ESP32-S3 there are two: those of the unit that captures samples.
* **On the ESP32-C5** it's the transmitter's power and clock, about once per millisecond. [Its driver](C5_RADIO.md) refuses everything else that belongs to it.
* **If a check fails,** the radio loses its power, and nothing works until it is opened again. On the ESP32-S3 and C6, that was tested with a check that has to fail.
* **No transmission was found with a second receiver beside it.** One ESP32-S3 listened at 2253, 2441 and 2607 MHz while another one went through everything the driver does, and then they swapped. That made 14 recordings. At 2253 MHz, where it is quiet, the listener would have noticed a packet 51 dB weaker than those of the access points near by. But neither board heard the other one's crystal or oscillator, and nobody has checked how far apart they are or whether they have antennas. So this does not show how well the listener hears the other board at all.

## Where the driver comes from

Espressif documents the registers for power and clocks, but not those of the radio. For the ESP32-C5, [its own page](C5_RADIO.md#where-the-driver-comes-from) says where they come from. For the ESP32-S3 and C6, the work was split in two:

* **One side wrote a hardware specification.** It studied published documentation, projects under permissive licences, projects under the GPL (only for facts about the hardware), and Espressif's library [esp-phy-lib](https://github.com/espressif/esp-phy-lib), commit `cecd9b9`, which is under Apache-2.0.
* **The other side wrote this driver,** from that specification and from Espressif's headers and manuals. It did not read any radio source under the GPL.
* **It is not a clean-room implementation.** Many register values of the analog part derive from Espressif's library. So the files that use them are under Apache-2.0 only and say so in their first line. The library itself is neither linked nor needed.

Credit where it is due:

* **[ESPARGOS](https://github.com/ESPARGOS/esp-sdr)** first published how to capture raw samples on ESP32 chips.
* **Konrad Beckmann** found that the ESP32-C6 also receives through other products of its mixer.
* **[simantic-dev](https://github.com/simantic-dev/esp-open-radio)** (MIT) **and [h0m3us3r](https://github.com/h0m3us3r/eSpDR)** (0BSD) published the measurements behind the PLL and behind the order in which the receive chain is switched on.
* **The decoders** are written from the standards: Bluetooth Core Specification, IEEE 802.11, and 3GPP TS 36.211, 36.212 and 36.331.
