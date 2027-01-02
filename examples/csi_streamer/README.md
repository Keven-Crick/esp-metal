<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Wi-Fi channel estimates for `rf_sense`

**Optional, and not zero-SDK.** This example needs ESP-IDF v5.x, and Espressif's closed Wi-Fi library does the receiving. The images in [baremetal/](../../baremetal/README.md) have no Wi-Fi and cannot do this.

With every packet the library estimates how each of its subcarriers arrived. That is called channel state information, CSI. Somebody who moves or breathes near the radio link changes it. The example gives the estimates to [rf_sense.c](../../baremetal/dsp/rf_sense.c), the same file that the zero-SDK images use, and prints the same `SENSE1` lines. [rf_sense.h](../../baremetal/dsp/rf_sense.h) says what the states mean and what they do not. It shows no positions, no bodies and no number of people, and it is not for medical or safety use.

**Status: L2.** It builds for the classic ESP32, ESP32-C3, ESP32-S3, ESP32-C5 and ESP32-C6. It has not run on a board yet, so nobody has checked how well it works in a real room.

## Build it and look

From the root of this project, in a shell with ESP-IDF's `export.sh` loaded. Use the name of your chip: `esp32`, `esp32c3`, `esp32s3`, `esp32c5` or `esp32c6`.

```bash
idf.py -C examples/csi_streamer -B build/csi_esp32c3 set-target esp32c3 build
```

The next command overwrites the flash of the board. [Back it up first](../../SKILL.md#backup-first).

```bash
idf.py -C examples/csi_streamer -B build/csi_esp32c3 -p PORT flash
```

Then open [web/sense.html](../../web/sense.html) in Chrome or Edge on a computer and press **Connect board**. Only one program at a time can use the port, so close `idf.py monitor` first.

## What it does

It listens for 0.3 s on every channel and then follows the access point that sent the most packets. After 5 s of silence it looks again. It stays with one sender because each one reaches the board on other paths through the room.

It starts neither a station nor an access point, so it connects to nothing, sends no packets and needs no password. When the radio starts, Espressif's library calibrates it. Nobody has measured whether that can be received outside the board.

It looks at the headers of packets and at nothing inside them. It prints no addresses, because public maps say where access points stand, and a log would give away where you are. It calls them `AP 1`, `AP 2` and so on, in the order in which it followed them.

## If it finds no access point

At 2.4 GHz many access points send their beacons in the old 802.11b format. That has no subcarriers, so there is nothing to estimate. One of these helps:

* Switch 802.11b off in the settings of the access point, or set its lowest rate to 6 Mbit/s.
* Give it something to send, for example with a `ping` from a computer on the cable to a phone in the Wi-Fi.
* Use 5 GHz, where all packets have subcarriers. Of these chips only the ESP32-C5 receives there.

## Placement

* Put the board a few metres from the access point, and look for motion near the line between them.
* Keep fans, curtains and pets away from it. The program cannot tell them from people.
* Beacons alone make about 10 packets per second. In computed rooms that was enough for walking and breathing. Short bursts were only found reliably from 50 per second on.
* Start it while nothing moves. A breathing rate needs 38 s without motion.
