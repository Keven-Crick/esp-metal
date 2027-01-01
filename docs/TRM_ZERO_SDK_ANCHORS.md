# Execution and register reference

## Shared core

The ROM loads two SRAM records. Flash mode then maps physical page zero, including code at 0x6000 and constants at 0x7000. See [startup](../baremetal/core/boot.c), [cache setup](../baremetal/core/xip.c), [vectors](../baremetal/IRQ.md) and [CPU1](../baremetal/CPU1.md). S3 enables TSENS clock bit 29 at 0x60008904 and requires READY bit 8 at 0x60008850. Raw codes are not temperatures in degrees. For current instrument commands use the [core guide](../baremetal/README.md).

## Earlier single-core RAM probes only

All layouts, clock estimates and console commands below refer to archived probes, not the current dual-mode images.

Sources: Espressif [C3 v1.4](https://www.espressif.com/sites/default/files/documentation/esp32-c3_technical_reference_manual_en.pdf), [ESP32 v5.9](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf) and [S3 v1.8](https://www.espressif.com/sites/default/files/documentation/esp32-s3_technical_reference_manual_en.pdf). All addresses are hexadecimal. The register table uses the peripheral maps and register summaries, not SDK headers.

| Register or pair, in order | C3 | ESP32 LX6 | S3 LX7 |
|---|---|---|---|
| TIMG0 WDTWPROTECT / WDTCONFIG0 | 6001F064 / 6001F048 | 3FF5F064 / 3FF5F048 | 6001F064 / 6001F048 |
| RTC WDTWPROTECT / WDTCONFIG0 | 600080A8 / 60008090 | 3FF480A4 / 3FF4808C | 600080B0 / 60008098 |
| RTC SWD_WPROTECT / SWD_CONF | 600080B0 / 600080AC | not listed | 600080B8 / 600080B4 |
| USB_SERIAL_JTAG EP1 / EP1_CONF | 60043000 / 60043004 | not present | 60038000 / 60038004 |
| UART0 FIFO / STATUS / CLKDIV | 60000000 / 6000001C / 60000014 | 3FF40000 / 3FF4001C / 3FF40014 | 60000000 / 6000001C / 60000014 |
| SYSTEM SYSCLK_CONF / CPU_PER_CONF | 600C0058 / 600C0008 | see below | 600C0060 / 600C0010 |
| RTC CLK_CONF | 60008070 | 3FF48070 | 60008074 |

Classic ESP32 uses DPORT_CPU_PER_CONF at 3FF0003C with RTC_CNTL_CLK_CONF. On C3 and S3 check SYSTEM_PLL_FREQ_SEL and SYSTEM_CPUPERIOD_SEL along with the selected system clock. The 160 MHz C3 and 240 MHz Xtensa targets are not assumed reset speeds. These addresses alone do not configure or lock a PLL. Watchdog protection and configuration are separate. Do not transfer a watchdog field mask between devices or equate automatic feeding with disabling.

## Cycle measurements

C3 TRM registers 1.12 to 1.14 specify `mpcer` (0x7E0, bit 0 selects CYCLE), `mpcmr` (0x7E1, bit 0 COUNT_EN, bit 1 COUNT_SAT) and `mpccr` (0x7E2, 32-bit count). Select cycles alone, enable counting and clear saturation for wrapping differences. Read `csrr rd, 0x7E2` in machine mode. WFI cycles do not count. The CSR table does not establish `mcycle` support.

The Xtensa performance guides describe per-core cycle timing. Neither Xtensa chip manual reviewed here establishes the exact `rsr.ccount` assembler spelling. S3 chapter 1 documents PIE SIMD but does not establish a `wsr.cpenable` bit assignment. Neither bit 0 nor bit 3 is certified here. Do not infer a mask from the existence of vector instructions.

## Download state and placement

[load-ram](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/esptool/advanced-commands.html) loads an executable image, not an ELF directly. The [image format](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/advanced-topics/firmware-image-format.html) is little endian. Its 8-byte header starts with 0xE9, segment count and two flash parameter bytes, then the 32-bit entry. A 16-byte extended header follows. Each segment starts with a 32-bit load address and 32-bit byte count followed by the data. Include the required footer checksum. Only RAM segments work, including literals and constants. The transfer does not program flash. The executed program itself must also avoid flash writes.

Use download mode, not a running flash application. A wired bridge can use DTR and RTS. Otherwise hold BOOT during reset (GPIO9 on C3, GPIO0 on S3 and classic ESP32), observing the other board straps. Release BOOT and reset normally to boot existing valid flash firmware. This assumes unrestricted ROM downloads. On a single USB S3, identify the actual USB function. Reconfiguring USB pins, disabling Serial/JTAG or entering deep sleep can remove the console. Manual download reset may be needed. With `--no-stub`, early UART output can be lost.

| Chip | Selected TRM instruction / data windows, end excluded | esptool stub 1 text / initialized data / entry |
|---|---|---|
| C3 | 40380000..403E0000 / 3FC80000..3FCE0000 | 40380000 / 3FC96BB8 / 403806D2 |
| ESP32 | 400A0000..400C0000 / 3FFAE000..3FFE0000 | 400BE000 / 3FFDEBAC / 400BE658 |
| S3 | 40378000..403E0000 / 3FC88000..3FCF0000 | 40378000 / 3FCB2C00 / 40378C94 |

The last column is placement evidence from esptool metadata, **not free space while the stub runs**. Use `--no-stub` to remove that overlap. The C3 example has a halfword-aligned entry. Both Xtensa examples are word aligned. Choosing four-byte alignment for all three is conservative, not a universal loader requirement. C3 and S3 instruction and data windows above alias the same SRAM at equal offsets. Classic SRAM1 also has a reversed data alias outside the selected data window. The esptool target ranges are classifications, not ROM allocation maps. No collision-free application interval is established without the ROM revision's live stack and data bounds and the payload layout including BSS and stack.

## Tested layouts, not stub addresses

The following are the actual payloads. Each had two loadable segments. Counts are bytes in the image segments, excluding headers, padding and footer. BSS and stacks occupy additional RAM. The addresses worked on the tested revisions, not necessarily on another ROM or with another linker script.

| Chip | Entry | Instruction start / bytes | Initialized data start / bytes | BSS end (exclusive) | Stack top |
|---|---|---|---|---|---|
| S3 rev 0.2 | `0x4038010c` | `0x40380000` / 3,072 | `0x3fca0000` / 480 | `0x3fca2a00` | `0x3fcb0000` |
| ESP32 rev 3.1 | `0x400a400c` | `0x400a4000` / 3,604 | `0x3ffb4000` / 4,760 | `0x3ffbe2e0` | `0x3ffce000` |
| C3 rev 0.4 | `0x40380000` | `0x40380000` / 3,456 | `0x3fc90000` / 2,588 | `0x3fc93280` | `0x3fca0000` |

## Keeping the console open for the archived probes

Only use a matching, authorized board with a verified backup, compatible ROM download mode and a working reset path. Read [DISCLAIMER.md](../DISCLAIMER.md). Never flash these RAM files. Check wiring before loading: the LX6 code drives GPIO25 and uses GPIO32, including its pulls.

1. Keep exclusive control of the device. Hold one reader file descriptor open, with DTR and RTS released, across `esptool --chip CHIP --port PORT --no-stub --after no-reset load-ram FILE`. Use the matching chip name from `baremetal/`, its verified image and the unique device path. The reader must not consume bytes while esptool owns the protocol. A successful download is not proof that the program ran.
2. After esptool exits, read through the same descriptor. Reopening the port can pulse reset: we saw a return to flash boot on LX6 and lost the expected S3 response on an earlier attempt. The passing runs kept the descriptor open. USB Serial/JTAG remained active on S3 and C3. LX6 used UART0 at 115200 8N1.
3. On S3 send one ASCII `G`, read the WHO1, register and temperature lines, then send `T` for a tick. Wait for the next temperature line before the second `T`. Read the benchmark and `BEGIN` lines, then send `B` to start binary output. Stop the binary recording at the end of CLOSE, before `DONE`. LX6 and C3 start automatically. Record binary data after the LX6 `DATA` or C3 `BENCH1` line. Do not include console text in the EBM1 file.
4. If the console stalls, stop and reset. To leave the experiment, release BOOT and reset the board. We observed normal ROM-to-flash startup again on all three boards and compared full flash reads. A boot message is not a full test of the installed app.

## What execution clarified

* **C3:** A pilot faulted at `0x40380004` on a write to the separate `mie` CSR. The working startup clears `mstatus.MIE` with `csrci mstatus,8` instead. Another pilot stopped at TSENS raw zero. Enabling the SAR register clock and selecting XTAL/16 for TSENS together gave raw 94 to 96. We did not isolate which change was necessary. The CPU itself stayed at XTAL/2. `mpcer` and `mpcmr` read 1. `mpccr` (`0x7E2`) advanced 10,240,096 cycles over 512 USB SOFs observed at `0x60043024`.
* **S3:** `CPENABLE` was already `0xff` and stayed there after OR with `0x09`. PIE worked in that state. This does not identify a minimal enable mask. The CPU stayed on XTAL despite a PLL frequency selector setting of 480 MHz.
* **LX6:** Clock readbacks and `CCOUNT` agreed with nominal 40 MHz XTAL. Both watchdog enable bits were already clear. No active-to-disabled transition or cold PLL sequence was demonstrated.
