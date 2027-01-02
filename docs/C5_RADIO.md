<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# The receive-only radio of the ESP32-C5

Keven Crick. This file has everything about this radio in one place: what it receives, how to use it, how it was measured, and [where its driver comes from](#where-the-driver-comes-from). Espressif does not document this radio. The driver was worked out by analysing Espressif's library `libphy.a`, which is under Apache-2.0, and so are all files here that drive it.

All results are from one Seeed XIAO ESP32-C5 with the antenna that came with it, on 31 December 2026 and 1 January 2027. Most of them were measured before a [fix for the 2.4 GHz path](#where-the-pll-locks-tier-1). The tiers are those of [RF_EVIDENCE.md](RF_EVIDENCE.md): 1 the PLL locks, 2 the receiver responds, 3 an outside signal is confirmed, 4 it is decoded, 5 the sensitivity is measured.

| Range | Highest tier | What came in |
|---|---|---|
| 2096 to 2826 MHz | 4, at the frequencies on the right | The broadcast channels of LTE on eight carriers from 2120 to 2355 MHz and of 5G at 2157.65, 2510.55 and 2600.55 MHz, Bluetooth advertising at 2402, 2426 and 2480 MHz, and Wi-Fi at 2412, 2437 and 2462 MHz, all with right checksums |
| 4730 to 6364 MHz | 3 at 5220 and 5745 MHz, 2 or less elsewhere | The beacons of two Wi-Fi access points |
| Everything else, through harmonics of the PLL | 0 | Nothing so far. See [Harmonics](#harmonics) |

**How the decoding was done:** on a PC, from recordings that this receiver had made, and with [controls](#decoded-signals-tier-4). The scripts for that are not part of this repository.

**It never transmits.** The driver refuses the power, the clock and the two analog blocks of the transmitter, and checks them again at every step. These are checks inside the chip, not a measurement of its spectrum. Read [DISCLAIMER.md](../DISCLAIMER.md) before you connect an antenna.

## The live receiver

`APP=live_sdr` turns the board into a receiver for programs that speak `rtl_tcp`. An unmodified `rtl_433` recorded with it. SDR++ and GQRX speak it, too, but have not been tried yet. Every frequency that you pick there tunes the real PLL. It runs only from RAM, so the board's own firmware stays as it is.

```sh
make -C baremetal CHIP=c5 APP=live_sdr TARGET=ram OUT=/tmp/c5 &&
  esptool --chip esp32c5 --port "$PORT" --no-stub --after no-reset load-ram /tmp/c5/ebm_c5_live_sdr_ram.bin
python3 -B host/sdr_bridge.py serve --port "$PORT"
```

Then connect the program to `127.0.0.1:1234`. To get the board's own firmware back, unplug it or run `esptool --chip esp32c5 --port "$PORT" --after watchdog-reset flash-id`.

**Or in the browser, without the last command:** open `web/sdr.html` in desktop Chrome or Edge, press **Connect board** and then **Start**. The page shows the spectrum and a waterfall, tunes both ranges, and saves what came in. It needs no other program and no network. Tried with the board and Chrome 155 on Linux: at 2784 and 5280 MHz, with 250,000 and 480,000 samples per second, no frame was missing or damaged, and the line of the crystal was in the right place. If Linux closes the port at once after `esptool`, the page says what helps.

| Samples per second | Bits each for I and Q | Good for |
|---|---:|---|
| 25,000 to 250,000 | 8 | Most things. Flat within 0.2 dB over the middle 0.8 of the band, signals beside it at least 60 dB down |
| 250,001 to 480,000 | 4 | A wider view. Flat within 0.6 dB |
| 1,920,000 | 1 | LTE and other wide signals that are weak. A strong signal drowns the rest, and its image is only 14 to 26 dB down |

* **5 GHz:** commands of `rtl_tcp` end at 4.29 GHz. Add `--shift 3000000000` and tune to 2220 MHz for 5220 MHz.
* **Below 2096 MHz, from 2826 to 4730 MHz and above 6364 MHz it refuses to tune.** If a program asks for such a frequency, it gets silence until it picks another one. Many ask for 100 MHz when they start.
* **Beside the band, some signals still fold in:** those within 0.4 of the sample rate of a multiple of the rate at which the chip looks (1 MHz for 250,000 samples per second). They are 19 dB down at the edges and 38 dB in the middle tenth.
* **Don't tune right onto a signal, but 30 kHz or more beside it.** Around the middle of the band lies the receiver's own noise. At 2784 MHz it's 20 dB over the quiet parts of the band at 0.3 kHz from the middle, 12 dB at 1.5 kHz and about 8 dB at 10 kHz. At 5280 MHz it's 1 to 4 dB more. The board removes only the constant part, and with it anything that stands still at 0 Hz.
* **In most of our recordings, the 2.4 GHz path has humps about every 20 kHz on both sides of the middle,** up to 17 dB high at 20 kHz and 10 to 13 dB at 80 kHz, with quiet gaps between them. They are no radio signal: about every 49 us one sample is too loud, always in the same direction of the I/Q plane. These samples come in packets, about 240 of them per second, and that pace drifts. The humps are intermittent. How strong they were also depended on the frequency tuned before, until the [fix](#where-the-pll-locks-tier-1). CPU-load and PSRAM chip-select changes made no measurable difference. The source and coupling path have not been isolated. On the 5 GHz path there are none.
* **It stops by itself** above 65 C, and 10 seconds after the PC has stopped reading.

### Is a line real?

```sh
python3 -B host/sdr_bridge.py check --port "$PORT" --freq 2437000000
```

This listens at two PLL frequencies and two sample rates. A real signal keeps its radio frequency. Images, spurs of the chip and signals that fold in all move. Harmonics of the chip's own 48 MHz crystal also stay in place, but their frequencies are exactly known, so they are named as such.

Two limits: `real` means that a line comes from outside the chip, not that somebody transmits there. Another device near this board has a crystal whose harmonics come in at every multiple of 12 MHz from 2112 to 2556 MHz, about 20 ppm too high, and the check rightly calls them real. And beside a strong line the PLL makes spurs that move like an image through a third. The check then names a frequency where nothing is.

### On the board

Measured with the image of SHA-256 `1a20c3af...`, from RAM, for 8 seconds each. In these and all other streams of that session, 20 in all, no frame was lost and no look at the converter came late:

| | Frames arrived | CPU cycles left at the tightest moment |
|---|---|---|
| 250,000 at 2437, 2784 and 5280 MHz, 8 bits | All, 507 KB per second | 10, 24 and 21 |
| 200,000 at 2784 MHz, 8 bits | All | 84 |
| 480,000 at 2784 MHz, 4 bits | All | 13 |
| 400,000 at 2784 MHz, 4 bits | All | 55 |
| 1,920,000 at 2120 MHz, 1 bit | All | 11 |

The lowest value of all 20 streams was 8 cycles, in the first 16 ms after a start at 2437 MHz. Two earlier images with the same loops, `ef8785f9...` and `7b1e05cd...`, had up to 13 cycles less and up to 5 more in three such sessions. In other runs the second one went down to 5 cycles, and nothing came late there either. The first point below was measured with the first one.

* **An unmodified `rtl_433` recorded LTE and 5G with it.** It made nine recordings with 1 bit through `sdr_bridge.py`, the longest 59 seconds long, and none had a gap. LTE cells were in them at 2120, 2147.5, 2172.5 and 2355 MHz, and 5G cells at 2157.65, 2510.55 and 2600.55 MHz. On each of these frequencies at least one broadcast channel came out with a right checksum. Over the 59 seconds, the frequency of the cell and its timing gave the same error of the crystal, 7.118 ppm. One missing sample in the middle makes them differ by 0.013 ppm.
* **Tuning through `rtl_tcp`:** six frequencies at 2.2, 2.8 and 5.3 GHz. Each time a line of the crystal was where it belongs, to within 120 Hz.
* **The restarts of the hardware sums leave no visible lines:** 59 dB or more below a strong line at 2784 MHz, where the noise is. The mirror image is that of the chip itself, 26 dB down there and 19 dB at 5280 MHz.

`bench/c5_live.py` repeats all this except for LTE, in about two minutes. With `--simulated` it runs without a board.

### How it works

The chip has no public way to stream its converter. But its hardware adds up I and Q of the 80 MHz converter, and these sums can be read while they grow. So a sample is the difference between two readings, and nothing is lost in between. After 32,768 values the hardware stops, so every 96,000 CPU cycles a new sum starts, which costs 39 +- 2 cycles. The sample after that is scaled up by what it lacks.

At the highest rates the CPU has 125 to 250 cycles from one reading to the next, for the reading itself, the filters, the checksum, USB and the checks of the transmitter. What each of these costs was measured on the board:

| | CPU cycles at 240 MHz |
|---|---:|
| Reading I and Q | 30 |
| Writing a byte to USB | 18 to 20. The CPU can calculate meanwhile, but not use memory |
| Reading the power register of the radio | 65 to 79 alone, up to about 90 in the stream |
| Reading the clock | 3, and it waits for everything before it |
| A USB packet of 63 bytes, until the next can be written | 24,000 on average, so 632 KB per second. With 64 bytes: 607 KB per second |

* **I and Q can't be read at once.** Q comes 15 cycles after I. With filters behind it, every other reading takes them the other way round, and then the difference cancels out. That is not possible with 1 bit, hence the image.
* **With 1 bit, 1 of 7,952 samples repeats the one before.** Checking the transmitter takes the time of its reading.
* **The constant part of I and Q** is up to 170 steps of the converter. After each tuning, the receiver's own correction brings it down to about 3 steps, and once to 6.5 after a change of band. The program follows and removes the rest.
* **The 2.4 GHz path mirrors its spectrum,** the 5 GHz path does not. The board turns it back.
* `baremetal/tests/test_live_sdr.c` runs the program on a PC with a simulated radio: size, side and purity of carriers, the restarts, all commands, and that it stops for good when a setting of the transmitter changes.

## Harmonics

A mixer can also receive at a fraction or a multiple of the frequency it is tuned to. A quarter of it would open 524 to 706 MHz, half of it 1048 to 1413 MHz, and a third of the 5 GHz range 1577 to 2121 MHz. **So far nothing from outside has come in that way, and no setting of the chip's dividers has been found that changes it.**

### What the mixers answer to

The chip's crystal has harmonics at all multiples of 48 MHz. They reach the mixers on short ways inside the chip and on the board. So they show which frequencies a mixer answers to, but not whether anything from the antenna gets that far. `bench/c5_lo_search.py` listened beside each of the 45 multiples where the PLL locks, 12 times in two runs. All fractions in this section are of the tuned frequency:

| Path | Fraction | Would receive | The crystal's line there, against the direct one |
|---|---|---|---|
| 2.4 GHz | 1/2 | 1048 to 1413 MHz | Mirrored and 28 to 40 dB weaker, at 5 of 8 places |
| 2.4 GHz | 1/4 | 524 to 706 MHz | 31 to 35 dB weaker, at 3 of 4 places |
| 2.4 GHz | 3 | 6.3 to 8.5 GHz | Mirrored and 11 to 34 dB weaker |
| 2.4 GHz | 5 | 10.5 to 14.1 GHz | 18 to 41 dB weaker |
| 5 GHz | 1/3 | 1577 to 2121 MHz | Mirrored, from 26 dB weaker to 1 dB stronger |
| 5 GHz | 5/3 | 7.9 to 10.6 GHz | On both sides, from 30 dB weaker to 4 dB stronger |

* **How a spur of the PLL looks different:** it makes two lines at equal distances from the direct one, always weaker than it by as much, and also where the crystal has no harmonic at that fraction. At 1/2, one of them can lie at the same place. So part of that line may be a spur.
* **At 1/6, 1/5, 1/3, 2/3 and 5/6 of the 2.4 GHz path there is nothing,** down to about 55 dB below the direct line in 23 longer recordings. The PLL runs at three times that frequency, so nothing on this path runs at a third of it.
* **A guess about the 5 GHz path:** it gets 3/4 of the PLL. If the chip makes that by mixing the PLL with a quarter of it, a quarter and 5/4 are left over, and those are just these two fractions.

### What came in from outside

Nothing. For most of these, a signal of the same kind was hidden in the same recordings, to see how weak it may be and still be found:

| Looked for | Through | Found | Hidden signals that were found |
|---|---|---|---|
| TV pilots, channels 14 to 36 | 1/4, 1/5, 1/6 and 2/9 | Nothing that counts | None hidden. Instead, the search was repeated at 61 places where no pilot can be. At 1/4, 9 of them did as well or better, at 1/5 it was 21. At 2/9 it was none, but only by a hair (1.30 against 1.28 dB), and one such case among the ways tried is no surprise |
| LTE at 739, 751 and 763 MHz, 60 s each | 1/3 | Nothing | All three at 35 dB per carrier below the noise |
| Ground stations that tell aircraft their distance (DME), at each whole MHz from 1048 to 1213, 0.26 s | 1/2 | Nothing | 2,700 pairs of pulses per second, 9 dB above the noise: those 12 us apart at 42 of 42 frequencies, those 30 us apart at 39. At 6 dB: 41 and 26 |
| Aircraft at 1090 MHz, 192 ms, and later 13 s with a tenth of the sample rate | 1/2 | Nothing | In the 13 s: 15 bursts of 120 us per second, 9 dB above the noise |
| LTE at 1930 to 1995 MHz, 2 s at each of 66 frequencies | 1/3 of the 5 GHz path | Nothing | 62 of 66 at 25 dB per carrier below the noise, and 28 at 27 dB |
| LTE at 2120 MHz, 60 s four times | 1/3 of the 5 GHz path | Nothing | 46 dB per carrier below the noise, with all four added up |

The last one says the most, because the 2.4 GHz path receives that same cell directly. Against the noise of each path, it is at least about 39 dB weaker on the 5 GHz path. So even if the mixer answers at a third, hardly anything from the antenna gets that far.

### Is there a switch for another divider?

The public headers describe none. So `bench/c5_lo_search.py` tried what they leave out. It changes one or two registers, listens beside a harmonic of the crystal and puts them back. If a mixer got another fraction of the PLL, the crystal's line would show up at another place:

| Tried on the board, for each path | Steps |
|---|---:|
| Each bit of the path's clock block, and of the PLL's block except for its tuning word. Once while it runs and once with a fresh start | 752 |
| Each value of each register in the path's clock block | 2,223 |
| Each two bits of it in different registers | 1,024 |
| Each value of each register in the PLL's block, except for its tuning word | 9,386 |

**None of them gives a mixer another fraction of the PLL.** Some switch the path off or make its own line weaker, and some move the PLL or give it spurs. Two kinds of false alarms were measured again at other frequencies:

* **Register 0x0E of the PLL:** more than half of its values make lines at 1/2 and 5/2 of the 2.4 GHz path, 14 to 31 dB below the direct one. They are spurs of the PLL: a pair, about equally strong, and missing at 1200 and 1392 MHz, where the crystal has harmonics that a real answer would have to show. That was checked for seven of these values.
* **Two single lines at the detection limit,** with two other registers, did not come back in 24 repetitions each, at three places where a real answer would have to show.

What this result covers:

* **How sure that is:** each register was read back right before and right after listening. One step shows lines down to 31 dB below the direct one on the 2.4 GHz path, and down to 18 dB on the 5 GHz path.
* **What has not been tried:** two bits in different registers of the PLL's block, three or more anywhere, and the other blocks of the radio.
* **The transmitter stayed off in every step,** as far as the chip itself can tell. Some of these bits could also belong to the clock of the transmitter, and nobody has measured what the board sends out with them.

`sdr_bridge.py serve --harmonic 1/3` tunes the PLL for a harmonic, for those who want to look further. A frequency is received through a harmonic only if [the check](#is-a-line-real) says so for that harmonic.

## The driver

`baremetal/c5/rf_rx.c` drives the radio, `rf_math.c` has the arithmetic and `stream.c` what streaming programs need. Three more things use it:

| Program | What it does |
|---|---|
| `APP=rf_rx` | Scans both ranges: where the PLL locks, and the power on each channel |
| `APP=c5_iq_probe` | Raw I and Q with 16 or 4 bits, one hardware window for each sample. `live_sdr` replaces it for listening |
| `bench/firmware/beacon_c5_main.c` | Power every 64 us, for the two tests of the rhythm of outside signals below |

**Most results below come from earlier builds.** They tune in the same way, except that they [reset a clock block too early](#where-the-pll-locks-tier-1) at 2.4 GHz. The images `cf380d5b...` of `rf_rx` and `fd7e3ef2...` of `c5_iq_probe` have the fix, and each has run once. Where the PLL locked, the late samples and the mirror images are included.

### Where the PLL locks (tier 1)

From nine runs with 358 tuning points each:

| | 2.4 GHz path (PLL / 3) | 5 GHz path (PLL x 3/4) |
|---|---|---|
| Outermost lock in all runs | 2096 and 2826 MHz | 4730 and 6364 MHz |
| Outermost lock in some runs | 2094, 2828 and 2830 MHz | 6366 to 6370 MHz |
| No lock at any point tried | 1600 to 2092 and 2832 to 3200 MHz | 3600 to 4725 and 6372 to 6800 MHz |
| Largest gap between points | 25 MHz | 50 MHz |
| Tuning steps | 122.1 Hz | 274.7 Hz |

At 2300 and 5400 MHz, one of the two settings of the oscillator never counts as locked. The right capacitor code there is 127, and the driver takes 125 to 130 for a calibration that has not moved from its start. The other setting locks, and the receivers try both.

A real lock ends on the same capacitor code from two different starting points. A false one follows the starting point. That was checked at the band edges and at four points inside each band.

* **The lowest bit of the tuning word does nothing.** Ten even words put a crystal line within 1 Hz of its place. Ten odd ones put it where the next lower even word does.
* Keep bits 7:6 of PLL register 6 at 3. At 0 or 1 the calibration returns believable but false codes.
* **Reset the clock block of the 2.4 GHz path (0x68) after the calibration, not before.** When it leaves reset, it adjusts itself to the PLL (registers 2 and 3) and then keeps that. Our driver did it too early until 1 January 2027, so the block stayed adjusted to the frequency before, and reception depended on that. To compare both orders, the receiver was tuned to six frequencies from 2120 to 2784 MHz, to each in three to five ways, and recorded 4 seconds each time. With the old order, the loud samples behind the [humps](#the-live-receiver) differed by 4.4 to 9.5 dB at the same frequency, and now by 0.1 to 1.1 dB. The mirror image of a line, at four of these frequencies, was 23 to 50 dB down, and now it's 25 to 28 dB. Espressif's library also resets this block last.
* Check the return value of `c5_rfpll_tune_rx()`. In three of the nine runs, one to five more points inside did not lock. The scan tries each point only twice, with one setting of the oscillator. With `tm7_override` at -1 the driver tries both, up to ten times in all.

### Power on each channel (tier 2)

Power over 141 ms per channel against a quiet channel, in three runs:

| Channel | Reference | Mean | Peak against peak |
|---|---|---|---|
| 2412 MHz | 2200 MHz | +22.1 / +22.3 / +22.9 dB | +23.1 / +23.7 / +23.6 dB |
| 2437 MHz | 2200 MHz | +19.1 / +18.8 / +18.5 dB | +23.5 / +24.2 / +24.2 dB |
| 2462 MHz | 2200 MHz | +9.1 / +9.4 / +9.9 dB | +22.3 / +21.9 / +22.9 dB |
| 5220 MHz | 4950 MHz | -0.4 / -0.4 / -0.4 dB | +9.4 / +9.3 / +9.4 dB |
| 5745 MHz | 4950 MHz | +5.7 / +9.9 / +3.8 dB | +28.5 / +28.9 / +24.7 dB |

Turning the gain from off to maximum raised the noise by about 23 dB at 2200 MHz and 9 dB at 5180 MHz.

### Beacons of Wi-Fi access points (tier 3)

An access point sends a beacon every 102.4 ms. The PC's own Wi-Fi card, a second receiver, reported each access point's beacon clock from a listen-only scan. That says when a burst must arrive. The rule was fixed before the recording.

| Channel | Predicted beacons present, out of 20, in six sweeps | Chance | Result |
|---|---|---|---|
| 5220 MHz | 16, 19, 18, 19, 20, 14 | 1 in 10 million | Received |
| 5745 MHz | 20, 20, 20, 20, 20, 19 | 2 in a million | Received |
| 5180 MHz | 0 to 2 | 0.93 | Not shown |
| 6135 MHz | 3 to 5 | 0.92 | Not shown |
| 2412 and 2437 MHz | mostly 20 | 0.25 to 0.47 | Not shown: so busy that any moment matches |

On 4950, 5900 and 6300 MHz, where the card heard no access point, no burst repeated. At 5745 MHz the PC was using the channel itself, but its traffic does not follow the access point's beacon clock. Data: [c5_beacons_2026-12-31.json](../bench/results/c5_beacons_2026-12-31.json).

```sh
make -C baremetal CHIP=c5 TARGET=ram APP=rf_rx MAIN=../bench/firmware/beacon_c5_main.c OUT=/tmp/beacon
python3 -B bench/beacon_find.py --self-check
mkdir run && python3 -B bench/beacon_run.py my_c5.json /tmp/beacon/ebm_c5_rf_rx_ram.bin --out run --sweeps 6 --wifi wlan0
python3 -B bench/beacon_find.py run
```

Edit `CHANNELS` in `beacon_run.py` for your place, with some that nobody uses as controls. The scan needs root. Network names are not stored, and access points only as hashes with a salt that is not kept ([why](RADIO.md#on-a-board)).

### The rhythm of cell towers (tier 2, later confirmed by decoding)

Cell towers repeat a pattern every 10 or 20 ms, and GPS keeps them all on the same clock. So the same error of the C5's own clock must show up on every tower channel. At 2120, 2135, 2148, 2172, 2511, 2596 and 2605 MHz it did, at +7.0 to +7.1 ppm, and the PC measured +6.96 +- 0.49 ppm on its own. At 2275 and 2325 MHz nothing repeated. At 2700 MHz something did, but on another clock. Its source is not known. Later the broadcast channels of eight LTE carriers were decoded. When the PLL was moved, each of them moved by 0.9995 to 1.0002 times as much, so they come in directly and not through a harmonic. Data: [c5_towers_2026-12-31.json](../bench/results/c5_towers_2026-12-31.json).

```sh
make -C baremetal CHIP=c5 TARGET=ram APP=rf_rx MAIN=../bench/firmware/beacon_c5_main.c OPT='-O2 -DFINE' OUT=/tmp/fine
python3 -B bench/tower_find.py --self-check
mkdir towers && python3 -B bench/beacon_run.py my_c5.json /tmp/fine/ebm_c5_rf_rx_ram.bin --out towers --sweeps 10 --gap-s 0 --channels 2120:0 2135:0 2148:0 2172:0 2511:0 2596:0 2605:0 2275:0 2325:0 2700:0
python3 -B bench/tower_find.py towers
```

Choose at least three channels that towers near you use, and some that nobody uses. The PC has to run chrony. `-DFINE` keeps the full resolution of weak signals.

### Decoded signals (tier 4)

Recorded on 31 December 2026 and evaluated on a PC. This shows what comes in at one place, not how sensitive the receiver is.

| Received | Radio frequency, MHz | Right checksums | With the PLL moved | First amplifier off |
|---|---|---|---|---|
| LTE | 2120, 2130, 2135, 2147.5, 2160, 2162.5, 2172.5, 2355 | Broadcast channel on all eight, in 2 s each | PLL at two or three places, 0.1 to 1 MHz apart: the signal moved by 0.9995 to 1.0002 times as much | Nothing on all eight |
| 5G | 2157.65, 2510.55, 2600.55 | Broadcast channel on all three, in 3 s each | PLL 250 kHz below and above: same radio frequency | Nothing on all three |
| Bluetooth advertising | 2402, 2426, 2480 | 8, 3 and 6 packets in 0.4 s each | 2402, PLL 100 kHz higher: the packets come in 100 kHz lower | 2402: nothing |
| Wi-Fi, 802.11b | 2412, 2437, 2462 | 41, 8 and 8 frames in 0.4 s each | 2412, PLL 100 kHz higher: the frames come in 100 kHz lower | 2412: nothing |
| Wi-Fi, OFDM | 5745 | Too wide for a checksum. But the header says how long the frame is, and that was right for 51 of 116. By chance it would be 0.4 | PLL 150 kHz higher: the frames come in 150 kHz lower | Nothing |

Beside the signals, at 2390 and 5732.5 MHz, there was nothing either. At 5220 MHz, 14 bursts came in within 0.1 s, but none could be read.

The factor for LTE tells how the signal came in: 1 is direct reception, and through a third of the PLL it would be 0.33. The drift of the crystal is taken out. All numbers, also of the searches that found nothing: [c5_on_air_2026-12-31.json](../bench/results/c5_on_air_2026-12-31.json).

### Raw I and Q with `c5_iq_probe`

It takes one hardware window for each sample and starts the next one afterwards, so it listens only part of the time.

| Samples per second | Bits | Frames lost | Samples that started late |
|---:|---:|---:|---|
| 50,000, 62,500 and 125,000 | 16 | 0 | 0 |
| 100,000 | 16 | 0 | 0, 0, 4, 140 and 1 of 128,000 in five runs, by 0.05 us at most |
| 142,857 | 16 | 0 | 35, 0, 58, 57 and 48 of 128,000 in the same runs, by 0.5 us at most |
| 166,667 | 16 | 0, 0, 2, 2 and 3 of 500 | 11 to 12 %. This is too fast for 16 bits |
| 166,667 to 320,000 | 4 | 0 in six runs, 73 of 4,688 in one where the PC had paused for 438 ms | 0 |
| 400,000 | 4 | 0 | up to 0.016 % |

Ten minutes at 125,000 per second gave 75,000,064 samples with none lost. That does not rest on the counters of the chip: a line of the crystal that also clocks the samples has to turn by the same angle from each sample to the next. One missing sample would be 57 degrees at once, and the largest jump was 4.3. `bench/c5_iq_long.py` does this check, `bench/c5_iq_harness.py` runs the program and `bench/c5_scout.py` makes the recordings of crystal lines.

In 16 recordings each, the mirror image of a strong line was 17.5 to 30.6 dB down at 2208 MHz and 19.3 to 23.0 dB at 5280 MHz. The two at 2208 MHz since the [fix](#where-the-pll-locks-tier-1) gave 30.0 and 30.5 dB.

### Ways that do not work

* **DMA:** the public list of its sources has no radio baseband.
* **The dump engine of the modem** can write to main memory and has public clock and memory bits, but its own registers are not described anywhere public.

## Where the driver comes from

**Espressif does not document this radio. So the register sequence of the driver was worked out from Espressif's public headers and by analysing Espressif's library `libphy.a`.** The library itself is not in this repository, it is not linked, and it is not needed to run the driver.

* **Which library:** `components/esp_phy/lib/esp32c5/libphy.a` of ESP-IDF v5.5.6, which is [esp-phy-lib](https://github.com/espressif/esp-phy-lib) at commit `5695f4f3`: 292,110 bytes, SHA-256 `dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb`, copyright Espressif Systems. Espressif offers it under Apache-2.0, in object form.
* **Licence here:** every file that drives this radio is under [Apache-2.0](../LICENSE-APACHE) only and says so in its first line. These are `rf_rx.c`, `rf_rx.h`, `rf_math.c` and `stream.c` in `baremetal/c5`, the three programs, the two in `bench/firmware`, and their tests.

| Part | Public? |
|---|---|
| How to talk to the analog blocks over the internal bus | Yes. ESP-IDF, `esp_hal_regi2c/esp32c5/regi2c_impl.c`, under Apache-2.0 |
| Which bits select a block | For 5 of 15: 0x61, 0x66, 0x69, 0x6A and 0x6D. In all five, the read bit is the select bit less 2 |
| Power and clock bits of the radio | Yes. The headers for the power unit and for the modem clocks |
| Registers of the PLL (0x63), of the clock dividers (0x65 and 0x68) and of the receive filters (0x6B) | No. For three related chips, the public headers name block 0x63 as the PLL's modulator, but describe none of its registers |
| Registers of the front end and the baseband (0x600A0000 and 0x600A7000) | No. Only a handful of addresses appear, for saving them during sleep |

The [technical reference manual](https://documentation.espressif.com/esp32-c5_technical_reference_manual_en.pdf) (version 1.1) does not help either: it marks everything from 0x6009B000 to 0x600AFFFF as reserved, which is where the whole radio is, and never mentions its PLL.

What came out of the analysis:

* **One table with 15 entries,** in `i2c_ana_read_mask()`, is the same as in the library.
* **Two routines take the same steps as the library's:** `i2c_ana_host_id()`, and the loop that repeats a calibration.
* **The values for start-up and tuning** are the larger part. About 170 places in `rf_rx.c` write to registers that no public source describes.

How the receivers stream, their filters, the search for harmonics and all measurements are our own. The registers that they use come from the same analysis.

**Other receiver projects for these chips:** no code or documentation of any was used for the live receiver, and the notes from the development of the driver name none.
