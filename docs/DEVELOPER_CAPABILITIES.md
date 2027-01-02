<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# What you can build on today

For each part of this project, this page says whether you can call it from your own program, on which chips, whether it has run on a real board, and what is missing. It is for people who want to build a game, a handheld, a synthesizer, an instrument or an app without an SDK. If you work with ESP-IDF or Arduino, see the [C99 libraries](LIBRARY_API.md) instead.

* **A small 2D game on an ESP32-S3: yes.** Drawing, a display, touch, keys from the PC and sound are there to call. Start with the template `game_2d`.
* **A synthesizer on an ESP32-S3, ESP32-C3 or classic ESP32: yes,** up to the input of an amplifier. Start with `synth_audio`. Knobs, MIDI and effects are missing.
* **An instrument, a sensor or a small robot on an ESP32-S3, ESP32-C3 or classic ESP32: partly.** Analog pins, PWM for lights and servos, I2C, a second serial port, SPI (S3 and C3), plain pins, and timers or pins that call your function are there to call. Encoders and CAN are not.
* **A handheld that runs on a battery: not yet.** It could not save a score or sleep. It can read its battery if the board connects that to an analog pin.
* **Nobody has looked at a picture or listened to a sound from this code yet.** Both were only checked through registers, DMA and checksums.

**Levels:** L2 is only built. L3 has run on a board from RAM. L4 has also started from flash after at least two resets, and L5 did so on two boards ([more](BENCH_RESULTS.md#evidence-by-chip-and-mode)). A level belongs to the exact image that ran. Your own program starts at L2, even if it is made of L4 parts.

## Ready to call

Paths begin at [baremetal/](../baremetal/README.md). Which source files go with a header is in the Makefiles of the [templates](../templates/), and for everything else in [baremetal/Makefile](../baremetal/Makefile).

| Part | Header | Chips | On a real board | Good to know |
|---|---|---|---|---|
| Start-up, text to the PC, clock, temperature | [core/ebm.h](../baremetal/core/ebm.h) | All six | S3 L5. C3, ESP32 and C5 L4. C6 L3. P4 L2 | `cycles()` starts over every 12 to 27 seconds, so only use differences. [radio/rx_timing.h](../baremetal/radio/rx_timing.h) has a clock that does not (S3, C3, C5), but it takes the timer of `irq_start()` and `ebm_timer_irq_start()` |
| Pins, for buttons and LEDs | [drivers/gpio_hal.h](../baremetal/drivers/gpio_hal.h) | S3, C3, ESP32 | L4 | On the classic ESP32, pins such as GPIO26 and GPIO33 ignore its pull-up. Use a resistor there. On the S3, a program in RAM starts with GPIO38 to 40 as outputs of the chip. To read one, also call `ebm_gpio_route_out(pin, EBM_GPIO_SIMPLE, 1)` |
| Drawing: rectangles, pictures with a transparent colour, 50% blending, tile maps, text | [gfx/ebm_gfx.h](../baremetal/gfx/ebm_gfx.h) | S3 with SIMD, the others in plain C | S3 L4. C3 L4 for rectangles and text. The others L2 | RGB565 only. It cannot turn, mirror or scale pictures. SIMD only helps if picture and target are equally far from a multiple of 8 pixels |
| The display of the Waveshare ESP32-S3-Touch-AMOLED-1.8 V2, with a CO5300 | [drivers/qspi_display.h](../baremetal/drivers/qspi_display.h) | S3 | L4, in the build before the current one | With both cores, 60 pictures per second at 40 MHz. They can tear, because the display's TE pin is not used |
| Touch, and the I/O chip of that board | [drivers/i2c_devices.h](../baremetal/drivers/i2c_devices.h) | S3, C3, ESP32 | CST820 and TCA9554 on the S3: L4, in the build before | The touch chip answers. Nobody has checked whether it finds a finger in the right place |
| I2C | [drivers/i2c_master.h](../baremetal/drivers/i2c_master.h) | S3, C3, ESP32 | L4. Six chips on that board in the build before, and an empty bus on the others | One bus. At most 31 bytes at a time, and your program waits for them |
| Synthesizer: four voices with envelopes | [audio/ebm_audio.h](../baremetal/audio/ebm_audio.h) | All six | S3, C3 and ESP32 L4, with the same samples. The others L2 | Three voices at 16 kHz take 1.3% of an S3 and 1.8% of a C3. Notes are in whole Hz. `synth_audio` shows how to get low ones exactly |
| Sound to an I2S amplifier | the same | S3, C3 | L4, in single blocks of 8 ms | The real rate can differ: 16,000 is 16,026, but 44,100 is 44,643, a fifth of a semitone too high. `ebm_i2s_calc_clkm()` tells you |
| Sound from the DAC | the same | ESP32 | L4. The values were read back | GPIO25, 8 bits, up to 40,000 per second. Its timer is also that of `irq_start()` and `ebm_timer_irq_start()` |
| Sound from a single pin | the same | S3, C3 | L4, but nothing was measured at the pin | Your program has to write every value on time. Needs a filter outside |
| The second core, and queues between the two | [drivers/cpu1_rt.h](../baremetal/drivers/cpu1_rt.h), [drivers/ebm_spsc.h](../baremetal/drivers/ebm_spsc.h) | S3, ESP32 | L4 | On the classic ESP32, give it [a code bank of its own](TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank) |
| FIR filter, window, dot product, FFT | [dsp/pie_kernels.h](../baremetal/dsp/pie_kernels.h), [dsp/ebm_fft.h](../baremetal/dsp/ebm_fft.h) | S3 with SIMD, the others in plain C | S3 L4. C3, ESP32 and C5 L4 for FFT and dot product | FFT with 256 or 1,024 points |
| Samples to the PC without loss, compressed or not | [drivers/capture_stream.h](../baremetal/drivers/capture_stream.h) | S3 | L4. L3 over the second USB controller | The template `pie_stream` shows it. [drivers/dwc2_otg_s3.h](../baremetal/drivers/dwc2_otg_s3.h) is faster, but only runs from RAM and takes the serial port away meanwhile |
| AES-256, SHA-256, random numbers, RSA | [drivers/crypto_hw.h](../baremetal/drivers/crypto_hw.h), [drivers/rsa_mpi_hw.h](../baremetal/drivers/rsa_mpi_hw.h) | S3, C3. RSA also ESP32 | L4 | The random numbers are not certified for anything |
| 8 MiB of PSRAM | [drivers/opi_psram.h](../baremetal/drivers/opi_psram.h) | S3 with octal PSRAM | L4, on one board | Call `ebm_opi_safe_handoff()` before you stop. If the program is cut off earlier, other firmware can fail until the power has been off |
| Radio receivers, and filters for them | [radio/ebm_radio.h](../baremetal/radio/ebm_radio.h), [c5/rf_rx.h](../baremetal/c5/rf_rx.h), [drivers/sx1262_rx.h](../baremetal/drivers/sx1262_rx.h), [dsp/sdr_decim.h](../baremetal/dsp/sdr_decim.h) | Inside S3, C5 and C6. S3 with an SX1262. Filters S3, C3, C5 | SX1262 and filters L4. Inside S3, C5 and C6 L3 | Receive only. Read [how to use it](RADIO.md), [what came in](RF_EVIDENCE.md), and [more about the C5](C5_RADIO.md) |
| Motion and breathing in a signal | [dsp/rf_sense.h](../baremetal/dsp/rf_sense.h) | S3, C3, ESP32, C5 | L4, with computed signals | Nobody has tried it in a real room |

## New: taken out of the demos

These were stuck inside demo programs, and now you can call them. What is L3 here ran with nothing connected to the pins.

| Part | Where | How it was before | Chips | On a real board |
|---|---|---|---|---|
| **Pictures larger than the RAM.** They are drawn in strips. While DMA sends one strip, your program already draws the next | [gfx/ebm_screen.h](../baremetal/gfx/ebm_screen.h), `screen.c` | The frame loop of the [game demo](../baremetal/apps/game_demo_s3_main.c), which needed both cores for that | S3, C3 | Drawing: S3 L3. Sending meanwhile, and the C3: L2 |
| **The Waveshare display with one call:** `ebm_panel_start_amoled18()`. `ebm_panel_start_window_dma()` sends without waiting for the end | [drivers/qspi_display.h](../baremetal/drivers/qspi_display.h) | Steps in `main()` of the same demo | S3. Sending also C3 | L2. On an S3 without this display it returned 0, as it should |
| **The voltage on a pin,** for a knob, a joystick, a sensor or a battery: `ebm_adc_open()` and `ebm_adc_read_mv()`. Samples without a gap: `ebm_adc_start()` and `ebm_adc_next()`. To see without a wire that it measures: `ebm_adc_pull_up()` | [drivers/ebm_adc.h](../baremetal/drivers/ebm_adc.h), `ebm_adc.c` | Three demos had their own copies, with a fixed pin or range and only raw readings | S3, C3, ESP32. Without a gap, and the pull-up: S3, C3 | [L3](BENCH_RESULTS.md#adc-and-pwm-to-call-l3). Nobody has compared the millivolts with a voltmeter. On the classic ESP32, only GPIO32 and 33 were shown to be the right pins |
| **PWM,** for a light, a servo or a motor behind a driver chip: `ebm_pwm_start()`, `ebm_pwm_duty()` and `ebm_pwm_pulse()` | [drivers/ebm_pwm.h](../baremetal/drivers/ebm_pwm.h), `ebm_pwm.c` | One channel inside `mcp_rpc`, and only from 100 Hz on, so not for servos | S3, C3, ESP32 | [L3](BENCH_RESULTS.md#adc-and-pwm-to-call-l3), as the chip itself sees its pins. No light, servo or motor was connected |
| **SPI,** for a sensor, a converter or another chip: `ebm_spi_init()` and `ebm_spi_xfer()`, in all four modes | [drivers/ebm_spi.h](../baremetal/drivers/ebm_spi.h), `ebm_spi.c` | A self-test with fixed rates. The display driver can only send | S3, C3 | [L3](BENCH_RESULTS.md#spi-uart-interrupts-and-timing-to-call-l3) without wires: the other side was the chip itself. **With a real SPI chip: L2.** The commands of an SD card are not included |
| **A second serial port,** for GPS, MIDI or another board: `ebm_uart_init()`, `ebm_uart_write()` and `ebm_uart_read()` | [drivers/ebm_uart.h](../baremetal/drivers/ebm_uart.h), `ebm_uart.c` | The same self-test, on S3 and C3 only | S3, C3, ESP32 | [L3](BENCH_RESULTS.md#spi-uart-interrupts-and-timing-to-call-l3) without wires, as above. **With another device: L2** |
| **A timer or a pin that calls your C function:** `ebm_timer_irq_start()` and `ebm_gpio_irq_attach()` | [drivers/ebm_irq.h](../baremetal/drivers/ebm_irq.h), `ebm_irq.c` | `irq_start()` only counts, and its handler is in assembly | S3, C3, ESP32 | [L3](BENCH_RESULTS.md#spi-uart-interrupts-and-timing-to-call-l3). It takes the timer of `irq_start()` |
| **How long the parts of your program take:** `EBM_PROBE_BEGIN()`, `EBM_PROBE_END()` and `EBM_PROBE_EMIT()` | [drivers/ebm_probe.h](../baremetal/drivers/ebm_probe.h) | Each demo had its own code for that | S3, C3, ESP32 | [L3](BENCH_RESULTS.md#spi-uart-interrupts-and-timing-to-call-l3). Only a build with `-DEBM_PROBE` measures. Any other is the same as without these lines, byte for byte |
| **Large text, and numbers** | [gfx/ebm_gfx.h](../baremetal/gfx/ebm_gfx.h) | Only 8 x 8 pixels, and the demo wrote its numbers itself | All six | S3 L3. The others L2 |
| **Sound without an end:** `ebm_i2s_ring_start()` and `ebm_i2s_ring_next()` | [audio/ebm_audio.h](../baremetal/audio/ebm_audio.h) | The demos sent single blocks, with a gap in between | S3, C3 | L3 |
| **A key from the PC without waiting:** `try_get()`. And `can_print()`, which tells whether a line goes out without waiting | [core/ebm.h](../baremetal/core/ebm.h) | Four demos had their own copy. On S3 and C3, every byte printed without a PC costs 0.2 s | S3, C3, ESP32. `try_get()` also C5 | L3. C5 L2 |

## Only inside a demo or a self-test

This code has run on real boards, unless it says otherwise. But you would have to take it out and give it functions to call first.

| You want | What there is | What is missing |
|---|---|---|
| To switch the transistors of an H-bridge for a motor: two outputs that are never on at the same time | The self-test in [mcpwm_hw.c](../baremetal/drivers/mcpwm_hw.c) (S3), at 20 kHz with a pause of 1 us | Functions to call. `mcpwm_hw.h` only offers that self-test |
| An ordinary SPI display | Settings for ST7789, ILI9341 and ST77922 in [qspi_display.h](../baremetal/drivers/qspi_display.h) (S3, C3) | **Nobody has connected one yet.** Expect to adjust offsets and colours |
| LED strips or infrared | Pulses for WS2812B and NEC in [rmt_hw.h](../baremetal/drivers/rmt_hw.h) (S3, C3) | Sending alone: it also receives on the same pin. And its 47 pulses are enough for one LED only |
| A rotary encoder | [pcnt_hw.c](../baremetal/drivers/pcnt_hw.c) (S3, ESP32) | Everything but the self-test |
| CAN | [twai_hw.c](../baremetal/drivers/twai_hw.c) (S3, C3) | Everything but the self-test |
| The speaker, battery, motion sensor and clock of the Waveshare board | [i2c_devices.h](../baremetal/drivers/i2c_devices.h) finds the chips | Their set-up. Until then, the board's own speaker stays silent |
| Small OLEDs and sensors: SSD1306, BME280, INA219, MPU6050 | The same file looks for them | Drawing and measuring. **None has been connected yet** |
| The 2 MiB of PSRAM in an ESP32-S3R2 | [quad_psram.c](../baremetal/drivers/quad_psram.c) | Everything but the self-test |
| To record eight pins at 40 MHz | [edma40_zero_discard_main.c](../baremetal/apps/edma40_zero_discard_main.c) (S3) | Functions to call. So far it records the chip's own test signals |
| Cores that interrupt each other | [smp_ipc.c](../baremetal/drivers/smp_ipc.c) (S3, ESP32) | Everything but the self-test |
| Data that survives a reset, in RTC memory | [rtc_persist.c](../baremetal/drivers/rtc_persist.c) (S3, C3) | Everything but the self-test. It is lost without power |

## Not there at all

* **Saving:** nothing in here writes to flash, and there are no files.
* **Wi-Fi and Bluetooth:** take ESP-IDF or Arduino for those.
* **USB:** no gamepads, no MIDI and no sound over USB.
* **Sound:** no input, no effects, no recorded sounds and no fifth voice.
* **Power:** the CPU always runs at full speed. There is no sleep.
* **Tools:** nothing turns a PNG or WAV file into a C array.

## Limits of every program

* **RAM:** the whole program is loaded into RAM, also when it starts from flash. Code can have 64 KiB. Data and stacks share 128 KiB on the S3, 104 KiB on the classic ESP32 and 64 KiB on the C3. Each core has a stack of 8 KiB.
* **Flash:** code and constants can have 24 KiB together, and 56 KiB with `make TARGET=flash XIP_OFF=0xe000`. On the classic ESP32 it is 20 and 52 KiB. So pictures and sounds have to be small: there is no function yet to read them from flash.
* **C:** there is no standard library, so no `printf`, `malloc` or `memcpy`. GCC calls some functions on its own, and then the program does not link: for 64-bit division, for dividing a `float`, for `double`, on the C3 for any `float`, and depending on the chip for copying or clearing a large struct. Use integers and loops. None of the programs here uses `float`.
* **Crashes:** after a wrong address, an S3 or a classic ESP32 stands still without a message. The watchdogs are off, so it stays that way until you reset the board.

## The templates for games, graphics and sound

```bash
bash scripts/new_app.sh ~/my-game --chip s3 --template game_2d && make -C ~/my-game
```

| Template | Chips | Change first | RAM left for your data |
|---|---|---|---|
| [`game_2d`](../templates/game_2d/main.c) | S3 | The level, the pictures and `step()` | 43 KiB |
| [`gfx_display`](../templates/gfx_display/main.c) | S3 | `draw()` | 53 KiB |
| [`synth_audio`](../templates/synth_audio/main.c) | S3, C3, ESP32 | The sounds, the tune and the pins | 105, 49 and 83 KiB |

The first two also run on an ESP32-S3 without a display, and tell the PC how fast they draw. **All three have run on real boards, from RAM and with nothing connected to the pins ([L3](BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3)).**

* **Pictures:** `game_2d` draws one of 368 x 448 pixels in 1.3 ms, and `gfx_display` in 1.9 ms. Sending it to a display takes longer. The first picture is exactly the one that plain C draws on a PC. A simulated display that fetches every strip as late as it can never got one that was being drawn into.
* **Sound:** it takes 1% of the CPU on the S3, 2% on the C3 and 3% on the classic ESP32, and had no gaps after the start. In Espressif's emulator, all three chips compute the same samples as a PC. The notes are right within 1 cent, and four of them sound at once. But on S3 and C3, all of them come out 3 cents higher, because the clock is off by that much.
* **Without a PC:** they go on, also if something opens the port for only a moment.
* **Not shown:** what they look like on a display, what they sound like, whether touch works, and whether they start from flash.
