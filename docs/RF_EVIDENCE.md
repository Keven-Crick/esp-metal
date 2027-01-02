<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# What the radio measurements show

Keven Crick. The receive-only drivers here, for the SX1262 and for the radios inside the ESP32-C5, ESP32-S3 and ESP32-C6, tune far outside the data sheet ranges of their chips. Tuning is not receiving, so every radio claim in this project names the highest tier it reached.

| Tier | What was shown | What it does not show |
|---|---|---|
| 1. PLL lock | The synthesizer reports lock at that frequency | That anything can be received there |
| 2. RF response | Measured power or RSSI changes with tuning, gain or a source on the board | That an outside signal was received |
| 3. Repeatable reception | The same outside signal appears in independent runs, and something other than this receiver shows where it comes from | That its content was recovered |
| 4. Decode | Packets or symbols were recovered and checked | Sensitivity |
| 5. Conducted sensitivity | Measured through a cable from a calibrated source | Range with an antenna |

* **The radio of the ESP32-C5 has reached tier 4:** LTE, 5G, Bluetooth and Wi-Fi came in from outside and were decoded. Everything about it is in [C5_RADIO.md](C5_RADIO.md).
* **The radios of the ESP32-S3 and ESP32-C6 have reached tier 4 at a few frequencies:** both received Wi-Fi beacons and Bluetooth, and the C6 also four LTE cells, all with the right checksum. Everything about both is in [RADIO.md](RADIO.md).
* **The SX1262 has only reached tier 2.** With it, no outside signal has been received yet at any frequency, and nothing has been decoded. The rest of this page is about it.

No calibrated source has been connected to any of them. All results come from one board each, except that two with an ESP32-S3 were tried.

| Radio | Board | Locks at | Data sheet | Highest tier |
|---|---|---|---|---|
| Radio of the ESP32-C5 (`CHIP=c5`, `APP=live_sdr`, `rf_rx` or `c5_iq_probe`) | Seeed XIAO ESP32-C5 | 2096 to 2826 and 4730 to 6364 MHz | 2402 to 2484 and 5180 to 5885 MHz | 4 at frequencies from 2120 to 2600.55 MHz, 3 at 5220 and 5745 MHz, [2 or less elsewhere](C5_RADIO.md) |
| Radio of the ESP32-S3 ([`ebm_radio.h`](RADIO.md)) | Two Seeed XIAO ESP32-S3 | 1860 to 2775 MHz | 2402 to 2484 MHz | 4 at 2402, 2412, 2437 and 2480 MHz, 2 at 1880, 1920, 2000, 2240, 2440 and 2680 MHz |
| Radio of the ESP32-C6 ([`ebm_radio.h`](RADIO.md)) | Seeed XIAO ESP32-C6 | 1800 to 2880 MHz | 2402 to 2484 MHz | 4 at 2120, 2135, 2147.5, 2172.5, 2402, 2412, 2426, 2437 and 2480 MHz, 2 at 400, 800, 1200, 1880, 1920, 2000, 2240, 2440, 2920, 3040 and 5760 MHz |
| SX1262 (`CHIP=s3 APP=sx1262_rx`) | Heltec WiFi LoRa 32 V4.3, ESP32-S3R2 version | 37.0 to 1430.0 MHz | 150 to 960 MHz | 2 |

## SX1262

Five sessions on the same board, each with one RAM run and two flash boots after a hard reset. Every run covers 301 tuning points and 505 RSSI points. The fifth session used the current image. The four builds before tuned in the same way, but the first of them did not release the pin locks described below.

### Lock (tier 1)

| Range | Result across the fifteen runs |
|---|---|
| 34.0 to 35.8 MHz | Never locked |
| 36.0 to 36.8 MHz | Sometimes locked |
| 37.0 to 1430.0 MHz | Locked at every point tried, 0.2 to 10 MHz apart |
| 1440.0 to 1448.0 MHz | Patchy: some points always, most sometimes, two never |

### Response (tier 2)

* **Own crystals:** harmonics of the board's 32 and 40 MHz oscillators showed up at all eight frequencies tried, from 96 to 1280 MHz, in all fifteen runs. They stood 3 to 21 dB above the local floor with the front end off. This shows that the receiver really tunes there. The source is on the board, so it is not reception.
* **Front end:** switching it on raised the RSSI between 863 and 928 MHz by 32.5 to 33.5 dB, the median of 131 points in each run. That includes the loss of the unpowered part, so it is not the amplifier's gain.
* **Outside its band:** the antenna and front end are made for 863 to 928 MHz. Readings of about -97 to -104 dBm at 400 to 406 and 433 to 438 MHz say little about what can be received there.

Seven LoRa listening windows of 350 ms (SF7 to SF12) heard no preamble and decoded no packets.

**A search for outside signals found none.** One exploratory run covered 430 to 440, 450 to 470, 750 to 800, 850 to 900 and 902 to 928 MHz, FM broadcast and the NOAA weather channels. A separate receiver on the same desk logged the first five bands and found no outside signal there either, so this mostly shows that a controlled source is needed. It is not evidence that the receiver is deaf.

### Using the driver

* In the low band, call `CalibrateImage` with odd codes. Even codes from 32 to 42 raised a calibration error every time, odd codes from 33 to 43 never did.
* After tuning past 1448 MHz, tune back into the band before calibrating again. Otherwise the calibration reports a lock error.
* **The stock firmware locks two of the front end's pins.** It locks GPIO2 and GPIO7 in the always-on section, and a USB reset keeps the lock. An earlier build then read -102 dBm with the front end on or off. The driver now releases every pin it uses in `RTC_CNTL_PAD_HOLD` (0x600080D8), each one only after it has a safe level. With GPIO2, GPIO5 and GPIO7 locked on purpose before each of the last nine runs, it read about -66 dBm with the front end on and -99 dBm with it off.

## Transmit protection

The driver refuses transmit settings in software. It passes only a fixed list of receive commands and registers, and holds both amplifier control pins low. In every run the refusal and register checks reported no transmit activity. These are checks inside the chip, not a spectrum measurement. Read [DISCLAIMER.md](../DISCLAIMER.md) before connecting an antenna.

**The Heltec's own firmware does transmit.** Our images never do, but the stock firmware sends LoRa near 868 MHz by itself as soon as it starts, about every 7 seconds for at least the first 45 seconds. How long it goes on is not known. A separate receiver picked it up. It ran before and after our tests, so the sessions as a whole were not free of transmissions. That band is licensed in the US: after restoring the stock firmware, do not let the board start it unless you may transmit there.

**To keep the board quiet, write `APP=heltec_park` to flash instead.** The image is 1008 bytes. It cuts the front end's power, holds the SX1262 in reset and releases the pin locks that the stock firmware leaves behind. Send it any character and it repeats its status line, which ends in `ok=1` while all pins are where they should be.

* **Checked on one board:** it reported `ok=1` from RAM, with five pins locked on purpose beforehand, and from flash after each of 1,242 hard resets in a row. An earlier build without the unlock step reported `ok=0` in the same state.
* **Checked from outside:** during those resets a Flipper Zero swept 850 to 900 MHz five times. No transmission was detected within the Flipper's measurement capabilities. Near 868 MHz it read -106.0 dBm at most, the same as before the test. With the stock firmware running it had read up to -23.5 dBm. The sweeps covered about 19 of the 150 seconds, and a short burst can fall between two looks.
* **After 9 seconds without power,** an earlier build of this image started by itself, with all pins right. The current build has not been through a power loss yet.
* **Not done:** a byte-by-byte readback of the flash. The chip's own checksum of all 16 MB matches.

## What would move it up

Tier 3 needs an outside signal whose source is known from something other than the receiver under test: a second receiver that times it, or the signal disappearing when its source or the antenna is removed. Tier 4 needs a decoder for it. Tier 5 needs a calibrated generator and a cable.
