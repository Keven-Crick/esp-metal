# Bench results | Keven Crick

## Explicit Scope Disclosures (Read First)

1. **Zero-programmed-discard `40 MHz x 8` Flash-XIP & hybrid SRAM->OPI-PSRAM GDMA (`edma40_zero_discard`):** Retires `sci_instrument`'s earlier `8,192`-sample (`204.8 us`) startup discard prefix by configuring zero programmed GDMA discard (`disc=0`), checking guard bits (`D7:D6 == 01`) on every byte including byte `0`, and verifying `0` interior width errors after each lane's first observed transition across `60/60` IRAM-quiesced Flash-XIP trials (`150 MiB`) and `82/82` hybrid SRAM->OPI-PSRAM trials (`> 172 MiB`, `0`-error boundary seam verified by `16/16` local 1-sample seam-drop controls) at `39.9883-39.9998 MB/s`. **Exact scope distinction:** Because internal `LEDC` stimulus is free-running and `zero_discard_audit.c` begins checking pulse widths after each lane's first observed transition, this proves **zero programmed GDMA discard (`disc=0`) and clean captured interior/seam timing**, explicitly distinct from independently VSYNC-phase-anchored absolute first-sample alignment. Internal `LEDC` -> `GPIO` matrix loopback verifies internal DMA/SRAM/PSRAM/SPI0 timing and arbitration only, not external pad timing.
2. **Three distinct display throughput regimes (never conflated):**
   * **In-memory internal-SRAM `PIE` SIMD (`240 MHz` S3, `s3_gfx_amoled18`):** `900.94 MPix/s` `fill`, `540.80 MPix/s` `bswap16` (`15.781x` vs scalar), full `368x448` scene `4.716 ms` (`212.04 FPS`) in internal SRAM only.
   * **Full-frame `8 MiB` OPI PSRAM double buffers (`s3_toolkit_stress`):** `52.39 / 48.95 FPS` direct multi-layer (`32 KiB` DCache thrash ceiling) vs **`73.95 / 69.66 FPS`** (`320x480` / `368x448`) via 16-row SRAM-strip compositing including DCache writeback (`0` pixel mismatches).
   * **True physical 4-wire `CO5300` QSPI wire (`s3_gfx_amoled18`, `368x448` = `329,728 B`/frame):** Dual-core overlapped `CPU1 PIE || CPU0 GDMA` reaches **`30.14 FPS` @ `20 MHz`** (`9.938 MB/s`), **`60.13 FPS` @ `40 MHz`** (`19.825 MB/s`), and **`119.60 FPS` @ `80 MHz`** (**`39.436 MB/s` = `98.59%` of `40 MB/s` wire ceiling**, `1 us` CPU0 wait, `0` GDMA errors across `1,044` transfers/boot). Electrical/GDMA wire throughput and live `6/6` `I2C0` hardware slaves verified; no camera/eye inspection of pixels on glass.
   * **All `gfx_amoled18` figures come from the build before the current one** (`8abd5554...` from RAM, `55f8af14...` from flash). Its board was not available for the current images. They differ only in shared code: start-up, temperature limit, the USB name in the ID line and a compiler flag.
3. **3-chip live USB/UART MCP hardware RPC (`mcp_rpc`) & Web Serial caveat:** All three chip families (`ESP32-S3`, `$3` `ESP32-C3`, and classic `ESP32 LX6`) carry live physical `L3` RAM and `2x L4` flash boot (after a hard reset) silicon receipts over real stdio JSON-RPC 2.0 via pure-stdlib `host/mcp_server.py`. The static browser console (`web/index.html`) decodes real silicon `EBM1` captures offline and matches `esptool` wire bytes against a mock ROM. **From Chrome it has loaded four real boards: a classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5** ([below](#loading-a-board-from-chrome)).
4. **Levels are per image and per exact hash:** 88 of the 90 zero-SDK images (28 apps) for four chip families have run on a real board as exactly the files in the [table below](#memory-by-image). 46 ran from RAM (`L3`). 42 booted from flash after at least two separate hard resets (`L4`), one of them on two boards (`L5`). The two `gfx_amoled18` images have only run in the build before. The boards are two Seeed XIAO ESP32-S3, a Heltec WiFi LoRa 32 V4.3 (ESP32-S3R2 version), an ESP32-C3 board, two classic ESP32 boards and a Seeed XIAO ESP32-C5. Of the ten ESP32-C6 images, only the starter has run, from RAM (`L3`). The other nine and the four ESP32-P4 images are only built (`L2`), like the CMake library scaffolds for C6, C5, H2 and P4 and the RP2350 reference. See [PROVENANCE.md](PROVENANCE.md).
5. **Radio claims have their own scale:** oscillator lock, response, reception, decode and sensitivity are kept apart in [RF_EVIDENCE.md](RF_EVIDENCE.md).

## Evidence by chip and mode

L0 proposed; L1 source only; L2 built or cross-compiled; L3 checked on one device, from RAM (`0` flash bytes changed) or with a single flash boot; L4 repeated independent flash hard resets on one device; L5 repeated behavior on different boards. These are observations, not guarantees. A reset is not a power interruption. See exact per-hash receipts in [PROVENANCE.md](PROVENANCE.md).

| Chip | Zero-SDK Flash | Zero-SDK RAM | Flashed SDK Bench | Cross-Compiled Scaffold |
|---|---|---|---|---|
| ESP32-S3 | 18 of 19 apps: L5 `starter`, L4 the others. `gfx_amoled18` is L2 | 19 of 20 apps L3. `gfx_amoled18` is L2 | L3 captures | L2 |
| ESP32 LX6 | 8 of 8 apps L4 | 8 of 8 apps L3 | L3 | L2 |
| ESP32-C3 | 12 of 12 apps L4 | 12 of 12 apps L3 | L3 | L2 |
| ESP32-C5 | 4 of 4 apps L4 | 7 of 7 apps L3. Three of them receive, and only run from RAM | L0 | L2 |
| ESP32-C6 | 5 apps L2, none has run | 1 of 5 apps L3: `starter`. The others are L2 and have not run | L0 | L2 |
| ESP32-P4 | 2 apps L2, none has run | 2 apps L2, none has run | L0 | L2 |
| ESP32-H2 | L0 | L0 | L0 | L2 |

**ESP32-C6:** on 1 January 2027, its start-up code ran on a chip for the first time: on one Seeed XIAO ESP32-C6 (revision 0.1), from RAM, in programs that are not in this repository. At first it stopped before `main()`, because the bus to the analog part hung when it ran from the crystal. Since the fix it gets the 160 MHz of the PLL, as in ESP-IDF. Then three programs ran to their end, and the CPU ran at 160.00 MHz. The PLL now also gets its power before the bus takes its clock, as on the ESP32-C5. On 2 January, the starter and the [two radio programs](#one-receiver-for-three-chips-l3) ran in exactly this order. At first the starter's timer interrupt never came: on an ESP32-C6, an interrupt has to be enabled in the interrupt controller and also in the CPU's own `mie` register, which an ESP32-C3 does not have. Since that fix, `irq_test()` passes with 32 interrupts in 32.5 ms, and the image below printed its uptime for 10 s. The other nine images have not run on a chip yet. Nobody has tried a start from flash, a real power-up or another board either.

For every RAM image that ran, the whole flash was compared before and after, except for `heltec_park`, `split_bank` and `split_bank_bench`. None of these three contains code that writes flash. On S3 and C3 the core voltage was put back to its power-up setting before each run, because a USB reset keeps what the firmware before had set.

## Memory by image

All 104 `ebm_*.bin` images, in bytes. Two builds of each are bit-identical (`312/312` ELF, bin and JSON files), `nm -u` is empty and only project objects are linked. The packer counts ROM calls in the disassembly and stops the build if it finds one. DRAM is initialized data only; add BSS and reserved stacks for total internal data footprint. Stack is reserved, not measured peak use. XIP I/D counts mapped flash code and constants. Packed includes ROM image headers, digest and padding. PSRAM is the span that the app overwrites (octal-PSRAM apps restore `MR8[2:0]=5` on exit). The `split_bank` images also load 64 bytes into the second code bank, and the `split_bank_bench` images 3,264.

| Image | Level | Packed | IRAM | DRAM | BSS | Stack | Mapped XIP I | Mapped XIP D | PSRAM | ROM calls |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| c3_accel_suite_flash | L4 | 45120 | 13088 | 1264 | 26752 | 8192 | 2096 | 64 | 0 | 0 |
| c3_accel_suite_ram | L3 | 14192 | 12880 | 1232 | 26752 | 8192 | 0 | 0 | 0 | 0 |
| c3_audio_i2c_flash | L4 | 28736 | 13856 | 2304 | 10960 | 8192 | 2096 | 64 | 0 | 0 |
| c3_audio_i2c_ram | L3 | 16000 | 13648 | 2272 | 10960 | 8192 | 0 | 0 | 0 | 0 |
| c3_dsp_rmt_flash | L4 | 28736 | 10432 | 1904 | 13584 | 8192 | 2096 | 64 | 0 | 0 |
| c3_dsp_rmt_ram | L3 | 12176 | 10240 | 1856 | 13584 | 8192 | 0 | 0 | 0 | 0 |
| c3_instrument_flash | L4 | 28736 | 4832 | 608 | 7232 | 8192 | 2096 | 64 | 0 | 0 |
| c3_instrument_ram | L3 | 5280 | 4624 | 576 | 7232 | 8192 | 0 | 0 | 0 | 0 |
| c3_mcp_rpc_flash | L4 | 20544 | 12816 | 1536 | 29856 | 8192 | 1520 | 64 | 0 | 0 |
| c3_mcp_rpc_ram | L3 | 14192 | 12608 | 1504 | 29856 | 8192 | 0 | 0 | 0 | 0 |
| c3_rf_sense_flash | L4 | 28736 | 15664 | 2304 | 14368 | 8192 | 2096 | 64 | 0 | 0 |
| c3_rf_sense_ram | L3 | 17824 | 15472 | 2272 | 14368 | 8192 | 0 | 0 | 0 | 0 |
| c3_rx_timing_flash | L4 | 28736 | 19344 | 1024 | 3104 | 8192 | 2096 | 64 | 0 | 0 |
| c3_rx_timing_ram | L3 | 20224 | 19152 | 992 | 3104 | 8192 | 0 | 0 | 0 | 0 |
| c3_sci_instrument_flash | L4 | 28736 | 10016 | 1232 | 32032 | 8192 | 2096 | 64 | 0 | 0 |
| c3_sci_instrument_ram | L3 | 11088 | 9808 | 1200 | 32032 | 8192 | 0 | 0 | 0 | 0 |
| c3_sdr_dsp_bench_flash | L4 | 28736 | 15824 | 832 | 42816 | 8192 | 2096 | 64 | 0 | 0 |
| c3_sdr_dsp_bench_ram | L3 | 16496 | 15616 | 800 | 42816 | 8192 | 0 | 0 | 0 | 0 |
| c3_sec_bus_flash | L4 | 28736 | 21248 | 2544 | 28160 | 8192 | 2096 | 64 | 0 | 0 |
| c3_sec_bus_ram | L3 | 23072 | 20576 | 2416 | 28160 | 8192 | 0 | 0 | 0 | 0 |
| c3_starter_flash | L4 | 28736 | 3056 | 192 | 3104 | 8192 | 2096 | 64 | 0 | 0 |
| c3_starter_ram | L3 | 3104 | 2864 | 160 | 3104 | 8192 | 0 | 0 | 0 | 0 |
| c3_toolkit_stress_flash | L4 | 28736 | 19648 | 1824 | 38384 | 8192 | 2096 | 64 | 0 | 0 |
| c3_toolkit_stress_ram | L3 | 21312 | 19440 | 1792 | 38384 | 8192 | 0 | 0 | 0 | 0 |
| c5_bringup_flash | L4 | 28736 | 10976 | 1008 | 8512 | 8192 | 176 | 64 | 32 | 0 |
| c5_bringup_ram | L3 | 11776 | 10704 | 992 | 8512 | 8192 | 0 | 0 | 32 | 0 |
| c5_c5_iq_probe_ram | L3 | 29712 | 27200 | 2432 | 70720 | 8192 | 0 | 0 | 0 | 0 |
| c5_live_sdr_ram | L3 | 25344 | 24192 | 1072 | 7520 | 8192 | 0 | 0 | 0 | 0 |
| c5_rf_rx_ram | L3 | 20816 | 19264 | 1472 | 18512 | 8192 | 0 | 0 | 0 | 0 |
| c5_rf_sense_flash | L4 | 28736 | 16576 | 2336 | 14752 | 8192 | 176 | 64 | 0 | 0 |
| c5_rf_sense_ram | L3 | 18720 | 16304 | 2336 | 14752 | 8192 | 0 | 0 | 0 | 0 |
| c5_rx_timing_flash | L4 | 28736 | 21024 | 1088 | 4128 | 8192 | 176 | 64 | 0 | 0 |
| c5_rx_timing_ram | L3 | 21920 | 20768 | 1072 | 4128 | 8192 | 0 | 0 | 0 | 0 |
| c5_sdr_dsp_bench_flash | L4 | 28736 | 17552 | 896 | 43840 | 8192 | 176 | 64 | 0 | 0 |
| c5_sdr_dsp_bench_ram | L3 | 18240 | 17280 | 880 | 43840 | 8192 | 0 | 0 | 0 | 0 |
| c6_mcp_rpc_flash | L2 | 28736 | 13888 | 1584 | 29840 | 8192 | 176 | 64 | 0 | 0 |
| c6_mcp_rpc_ram | L2 | 15168 | 13536 | 1552 | 29840 | 8192 | 0 | 0 | 0 | 0 |
| c6_rf_sense_flash | L2 | 28736 | 16608 | 2336 | 13728 | 8192 | 176 | 64 | 0 | 0 |
| c6_rf_sense_ram | L2 | 18688 | 16288 | 2320 | 13728 | 8192 | 0 | 0 | 0 | 0 |
| c6_rx_timing_flash | L2 | 28736 | 21120 | 1072 | 3104 | 8192 | 176 | 64 | 0 | 0 |
| c6_rx_timing_ram | L2 | 21920 | 20784 | 1056 | 3104 | 8192 | 0 | 0 | 0 | 0 |
| c6_sdr_dsp_bench_flash | L2 | 28736 | 17392 | 864 | 42816 | 8192 | 176 | 64 | 0 | 0 |
| c6_sdr_dsp_bench_ram | L2 | 18000 | 17072 | 848 | 42816 | 8192 | 0 | 0 | 0 | 0 |
| c6_starter_flash | L2 | 28736 | 4992 | 256 | 3104 | 8192 | 176 | 64 | 0 | 0 |
| c6_starter_ram | L3 | 4992 | 4672 | 240 | 3104 | 8192 | 0 | 0 | 0 | 0 |
| esp32_accel_suite_flash | L4 | 41024 | 22192 | 1968 | 32896 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_accel_suite_ram | L3 | 23120 | 21168 | 1872 | 32896 | 16384 | 0 | 0 | 0 | 0 |
| esp32_dac_audio_flash | L4 | 24640 | 16672 | 1952 | 5408 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_dac_audio_ram | L3 | 18624 | 16672 | 1872 | 5408 | 16384 | 0 | 0 | 0 | 0 |
| esp32_instrument_flash | L4 | 24640 | 5536 | 752 | 7264 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_instrument_ram | L3 | 5792 | 5056 | 656 | 7264 | 16384 | 0 | 0 | 0 | 0 |
| esp32_mcp_rpc_flash | L4 | 20544 | 12720 | 1616 | 11296 | 16384 | 1568 | 64 | 0 | 0 |
| esp32_mcp_rpc_ram | L3 | 13856 | 12240 | 1536 | 11296 | 16384 | 0 | 0 | 0 | 0 |
| esp32_rf_sense_flash | L4 | 24640 | 14224 | 2352 | 14368 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_rf_sense_ram | L3 | 16096 | 13744 | 2272 | 14368 | 16384 | 0 | 0 | 0 | 0 |
| esp32_split_bank_bench_flash | L4 | 41024 | 17664 | 1104 | 80880 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_split_bank_bench_ram | L3 | 21984 | 17664 | 960 | 81024 | 16384 | 0 | 0 | 0 | 0 |
| esp32_split_bank_flash | L4 | 24640 | 4000 | 384 | 3120 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_split_bank_ram | L3 | 3824 | 3376 | 288 | 3120 | 16384 | 0 | 0 | 0 | 0 |
| esp32_starter_flash | L4 | 24640 | 4448 | 352 | 3136 | 16384 | 1936 | 64 | 0 | 0 |
| esp32_starter_ram | L3 | 4304 | 3968 | 256 | 3136 | 16384 | 0 | 0 | 0 | 0 |
| p4_mcp_rpc_flash | L2 | 28736 | 14576 | 1584 | 29968 | 8192 | 176 | 64 | 0 | 0 |
| p4_mcp_rpc_ram | L2 | 15808 | 14192 | 1536 | 29952 | 8192 | 0 | 0 | 0 | 0 |
| p4_starter_flash | L2 | 20544 | 5424 | 256 | 3104 | 8192 | 176 | 64 | 0 | 0 |
| p4_starter_ram | L2 | 5328 | 5040 | 208 | 3104 | 8192 | 0 | 0 | 0 | 0 |
| s3_accel_suite_flash | L4 | 45120 | 23520 | 2048 | 36032 | 16384 | 3840 | 64 | 0 | 0 |
| s3_accel_suite_ram | L3 | 25456 | 23520 | 1856 | 36032 | 16384 | 0 | 0 | 0 | 0 |
| s3_capture_stream_flash | L4 | 28736 | 13696 | 1152 | 34656 | 16384 | 3840 | 64 | 0 | 0 |
| s3_capture_stream_ram | L3 | 13952 | 12896 | 976 | 34656 | 16384 | 0 | 0 | 0 | 0 |
| s3_dsp_rmt_flash | L4 | 32832 | 22224 | 3120 | 59744 | 16384 | 3840 | 64 | 0 | 0 |
| s3_dsp_rmt_ram | L3 | 24416 | 21424 | 2912 | 59744 | 16384 | 0 | 0 | 0 | 0 |
| s3_edma40_zero_discard_flash | L4 | 45120 | 19776 | 2704 | 64048 | 16384 | 5920 | 4160 | 8388608 | 0 |
| s3_edma40_zero_discard_ram | L3 | 26560 | 20080 | 6400 | 64000 | 16384 | 0 | 0 | 8388608 | 0 |
| s3_gfx_amoled18_flash | L2 | 32832 | 22960 | 3088 | 68464 | 16384 | 3840 | 64 | 0 | 0 |
| s3_gfx_amoled18_ram | L2 | 25168 | 22176 | 2912 | 68464 | 16384 | 0 | 0 | 0 | 0 |
| s3_gfx_bench_flash | L4 | 28736 | 20576 | 2816 | 83792 | 16384 | 3840 | 64 | 0 | 0 |
| s3_gfx_bench_ram | L3 | 22400 | 19696 | 2624 | 83776 | 16384 | 0 | 0 | 0 | 0 |
| s3_heltec_park_flash | L4 | 1072 | 912 | 80 | 0 | 16384 | 0 | 0 | 0 | 0 |
| s3_heltec_park_ram | L3 | 1072 | 912 | 80 | 0 | 16384 | 0 | 0 | 0 | 0 |
| s3_instrument_flash | L4 | 28736 | 11984 | 1472 | 85520 | 16384 | 3840 | 64 | 8388608 | 0 |
| s3_instrument_ram | L3 | 9360 | 8368 | 912 | 85520 | 16384 | 0 | 0 | 0 | 0 |
| s3_live_scope_flash | L4 | 28736 | 10048 | 880 | 84976 | 16384 | 3840 | 64 | 0 | 0 |
| s3_live_scope_ram | L3 | 9776 | 9024 | 672 | 84976 | 16384 | 0 | 0 | 0 | 0 |
| s3_mcp_rpc_flash | L4 | 20544 | 14720 | 1536 | 29856 | 16384 | 2912 | 64 | 0 | 0 |
| s3_mcp_rpc_ram | L3 | 15456 | 14016 | 1360 | 29856 | 16384 | 0 | 0 | 0 | 0 |
| s3_otg_stream_ram | L3 | 10176 | 9888 | 208 | 26384 | 16384 | 0 | 0 | 0 | 0 |
| s3_pie_dsp_bench_flash | L4 | 28736 | 13280 | 1584 | 35728 | 16384 | 3840 | 64 | 0 | 0 |
| s3_pie_dsp_bench_ram | L3 | 13952 | 12480 | 1392 | 35728 | 16384 | 0 | 0 | 0 | 0 |
| s3_rf_sense_flash | L4 | 28736 | 17504 | 2496 | 14368 | 16384 | 3840 | 64 | 0 | 0 |
| s3_rf_sense_ram | L3 | 19104 | 16704 | 2320 | 14368 | 16384 | 0 | 0 | 0 | 0 |
| s3_rx_timing_flash | L4 | 28736 | 20592 | 1184 | 3104 | 16384 | 3840 | 64 | 0 | 0 |
| s3_rx_timing_ram | L3 | 20896 | 19808 | 1008 | 3104 | 16384 | 0 | 0 | 0 | 0 |
| s3_sci_instrument_flash | L4 | 32832 | 22240 | 2304 | 106032 | 16384 | 3840 | 64 | 8388608 | 0 |
| s3_sci_instrument_ram | L3 | 23616 | 21424 | 2112 | 106032 | 16384 | 0 | 0 | 8388608 | 0 |
| s3_sdr_dsp_bench_flash | L4 | 28736 | 19056 | 1072 | 46608 | 16384 | 3840 | 64 | 0 | 0 |
| s3_sdr_dsp_bench_ram | L3 | 19232 | 18256 | 896 | 46608 | 16384 | 0 | 0 | 0 | 0 |
| s3_sec_bus_flash | L4 | 32832 | 22192 | 2752 | 28160 | 16384 | 3840 | 64 | 0 | 0 |
| s3_sec_bus_ram | L3 | 23584 | 21024 | 2480 | 28160 | 16384 | 0 | 0 | 0 | 0 |
| s3_starter_flash | L5 | 28736 | 5808 | 464 | 3152 | 16384 | 3840 | 64 | 0 | 0 |
| s3_starter_ram | L3 | 5264 | 4912 | 272 | 3136 | 16384 | 0 | 0 | 0 | 0 |
| s3_sx1262_rx_flash | L4 | 32832 | 23552 | 2352 | 8160 | 16384 | 3840 | 64 | 2097152 | 0 |
| s3_sx1262_rx_ram | L3 | 25088 | 22832 | 2176 | 8160 | 16384 | 0 | 0 | 2097152 | 0 |
| s3_toolkit_stress_flash | L4 | 45120 | 32528 | 3456 | 64992 | 16384 | 3840 | 64 | 8388608 | 0 |
| s3_toolkit_stress_ram | L3 | 35072 | 31728 | 3264 | 64992 | 16384 | 0 | 0 | 8388608 | 0 |

## 3-Chip Live USB/UART MCP Hardware RPC (`mcp_rpc`, L3 & L4 across S3, C3, and Classic ESP32)

The current images ran on a XIAO ESP32-S3, an ESP32-C3 board and a classic ESP32 (ESP32-D0WD-V3), each once from RAM and twice from flash after a hard reset. Each time, [rpc_check.py](../bench/README.md#run-an-image-and-keep-everything-it-prints) called all seven tools through `host/mcp_server.py` and checked the answers:

* **`esp_gpio`:** an output reads back high and low, a free pin follows the weak pull-up and pull-down, and protected pins are refused.
* **`esp_pwm`:** 10 kHz gives 20 edges in 2 ms on the pin. A protected pin and a frequency below the limit are refused.
* **`esp_adc`:** an open pin reads 0 or 1 when pulled down and 4,095 when pulled up.
* **`esp_i2c_scan`:** with nothing attached, all 112 addresses give a clean "no", without a timeout.
* **`esp_scope`:** 256 samples at 50,000 per second arrive complete, with the right CRC-32C. Longer captures and other rates are in [the next section](#usb-oscilloscope-esp_scope).
* **`esp_whoami`, `esp_temp`:** answered 11 times each per run.

After a run from RAM, the chip's own checksum of its whole flash was unchanged. After the runs from flash, every board got its own firmware back.

**Round trip of 20 short calls,** `esp_temp` and `esp_whoami` in turn, in ms. All three boards were connected to the same Linux PC, which was testing other boards at the same time. No time of a language model is included.

| Run | Level | Fastest | Median | 19th of 20 | Slowest | Median, serial port only | Scope, 256 samples |
|---|---|---:|---:|---:|---:|---:|---:|
| ESP32-S3, RAM | L3 | 0.959 | 1.966 | 4.001 | 12.841 | 1.413 | 14.8 |
| ESP32-S3, flash, start 1 | L4 | 1.030 | 2.038 | 3.196 | 3.402 | 1.931 | 15.8 |
| ESP32-S3, flash, start 2 | L4 | 1.353 | 2.067 | 3.232 | 3.431 | 1.973 | 15.8 |
| ESP32-C3, RAM | L3 | 2.359 | 2.739 | 5.960 | 5.969 | 2.584 | 11.4 |
| ESP32-C3, flash, start 1 | L4 | 2.459 | 2.979 | 3.370 | 3.460 | 2.871 | 11.0 |
| ESP32-C3, flash, start 2 | L4 | 2.417 | 3.043 | 3.995 | 6.039 | 2.905 | 10.9 |
| Classic ESP32, RAM | L3 | 12.869 | 23.365 | 33.378 | 33.489 | 22.847 | 105.5 |
| Classic ESP32, flash, start 1 | L4 | 12.788 | 23.027 | 33.280 | 33.384 | 22.819 | 105.5 |
| Classic ESP32, flash, start 2 | L4 | 12.884 | 23.559 | 34.864 | 36.124 | 22.910 | 105.5 |

* **The classic ESP32 is slower because of its serial link.** At 115,200 baud, a long `esp_whoami` answer of about 320 bytes alone takes 28 ms. S3 and C3 have USB inside the chip.
* **The times also depend on the PC.** On another one, the build before took about 1.1 ms with the S3 and 2.6 to 2.8 ms with the C3 (medians).
* **The first call after opening the port** of a classic ESP32 used to fail, because its USB chip repeats old data until the board sends something new. With the server before, it failed in 10 of 10 fresh connections, with the current one in none of 10.
* **Four faults of our own that only a real classic ESP32 showed.** An earlier build (`9fd75150...`) had passed every check on the PC. (1) PWM gave no signal, because two clock settings were missing (`LEDC_CLK_EN` and `TICK_SEL_HSTIMER0`). (2) Pins such as GPIO26 and GPIO33 take their weak pulls from `RTC_IO`, not from `IO_MUX`. (3) The ADC needs the Hall sensor and its amplifier off, its own power forced on, and the pin switched to analog in `RTC_IO`. (4) `esp_scope` had neither a fixed pace nor a test signal on this chip. All four are fixed, and the images for S3 and C3 did not change.

## USB oscilloscope (`esp_scope`)

The scope takes one snapshot of up to 4,096 samples. The current images were tested on a XIAO ESP32-S3, an ESP32-C3 board and a classic ESP32, each once from RAM and twice from flash after a hard reset. Nothing was connected to the pin. The chip moved it up and down with its own weak pull resistors.

| Asked for, samples per second | 10,000 | 48,000 | 50,000 | 83,333 |
|---|---:|---:|---:|---:|
| Real rate, ESP32-S3 and ESP32-C3 | 10,000.0 | 48,076.9 | 50,000.0 | 83,333.3 |
| Real rate, classic ESP32 | 10,000.0 | 48,004.8 | 50,000.0 | 83,333.3 |
| Time per snapshot of 4,096 samples, ESP32-S3 | 0.51 s | 0.18 s | 0.18 s | 0.15 s |
| The same, ESP32-C3 | 0.44 s | 0.11 s | 0.11 s | 0.08 s |
| The same, classic ESP32 | 1.42 s | 1.10 s | 1.09 s | 1.06 s |

All 36 snapshots of the test signal were right:

* **Nothing missing:** 4,096 of 4,096 samples, no DMA error, all 8 checksums right.
* **The right rate:** each one has 160 whole pulses. 159 of them were 25 samples long. One was 75 samples long and began at sample 2,000, as it should. The CPU's clock times these pulses, not the ADC. So no sample was missing or doubled.

**What this does not show:** CPU and ADC share one crystal, so an error of the crystal itself would not be noticed. It also says nothing about volts. The classic ESP32 is slower because of its serial link at 115,200 baud.

### What happens above 83,333 samples per second

On ESP32-S3 and ESP32-C3, ESP-IDF allows at most 83,333 samples per second (`SOC_ADC_SAMPLE_FREQ_THRES_HIGH` in v5.5.6). The hardware can be asked for more, and then gives wrong values without reporting an error. This is what real boards did:

| Samples per second | ESP32-S3 | ESP32-C3 |
|---:|---|---|
| 83,333 | right | right |
| 86,207, 89,286 and 92,593 | right | not tested |
| 96,154 | **every measurement came twice** | no clear result |
| 100,000 | **every measurement came twice** | **only every second sample was taken** |

**The wrong captures looked perfect:** all samples there, no DMA error, all checksums right. Only the chip's own test signal gave them away. The CPU's clock times it, and the edges were no longer where they should be.

So there is some room above 83,333, but another chip may have less. The firmware refuses more on all chips, so there is only one limit to remember. The classic ESP32 takes its samples one by one and was right at 100,000 too.

### Measuring without gaps (`live_scope`)

`live_scope` measures one pin without a pause and sends the samples meanwhile. Both images ran on a XIAO ESP32-S3. Nothing was connected to the pin. The chip moved it with its own weak pull resistors, timed by the CPU's clock. The long runs are from the build before. Both builds measure and send with the same machine code: only the line that names the chip has changed.

| Started from | Samples per second | Length | Samples measured | Lost |
|---|---:|---:|---:|---:|
| RAM | 83,333 | 10 s | 833,536 | 0 |
| RAM | 50,000 | 10 s | 500,224 | 0 |
| Flash, first start | 83,333 | 10 s | 833,536 | 0 |
| Flash, second start | 83,333 | 10 s | 833,536 | 0 |
| Build before, RAM | 83,333 | **10 minutes** | 49,999,360 | 0 |
| Build before, RAM | 50,000 | 60 s | 3,000,320 | 0 |
| Build before, RAM, without the test signal | 83,333 | 10 s | 833,536 | 0 |
| Build before, RAM, without the test signal | 50,000 | 10 s | 500,224 | 0 |

* **Nothing missing, nothing doubled:** all 308,455 swings of the test signal were where they should be. The two captures without it only show that nothing was missing.
* **Lost samples are noticed.** When the PC stopped reading for 5 seconds, 377 to 726 blocks of 512 samples were lost. The CPU that measures, the CPU that sends and the PC each counted the same number, 8 of 8 times.
* **So is a failure on the board.** When a CPU was kept busy on purpose until the DMA overflowed, the capture ended as incomplete, 8 of 8 times.
* **It does not need much of the USB connection:** 0.20 to 0.40 bytes per sample with this signal, which is 17 to 33 KB per second at the highest rate. Uncompressed it is 2.05 bytes per sample or 171 KB per second.

**What this does not show:** CPU and ADC share one crystal, so an error of the crystal itself would not be noticed. It also says nothing about volts, and no signal from outside was connected. These are samples from the ADC. [`capture_stream`](USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3) sends more per second, but from memory: it tests the way to the PC, not the ADC.

## Zero-Programmed-Discard `40 MHz x 8` XIP & Hybrid SRAM->OPI-PSRAM GDMA (`edma40_zero_discard`, L3 & L4)

All `203` trials of the current images gave the expected result, from RAM and in two flash boots after a hard reset, on one `XIAO ESP32-S3` (`8 MiB` flash, `8 MiB` `80 MHz DDR` OPI PSRAM, rev `0.2`, mandatory `MR8[2:0]=5` `29050540` persisting across resets):

| Regime / Suite | Programmed Discard (`disc`) | SRAM Lead-In | Live Contention at `VSYNC=1` | Measured Outcome (Byte-`0` Guard + Interior Widths After 1st Edge + Seam) | Rate (`MB/s`) |
|---|---:|---:|---|---|---:|
| **Historical SDK Cell `11`** (untouched) | `0` | `0 B` | Uncontrolled SDK launch | **FAIL (`2/2/1/1` malformed runs; widths `1`, `19` vs `20`)** | `~40.0` |
| **`s3_sci_instrument`** | `8,192` (`204.8 us`) | `0 B` | `50 us` CPU0 PSRAM burst (`B32`) | `0` errors in all 15 captures. In three of them, `497` or `640` errors fell into the discarded prefix. `7/7` `EBM1` streams per run + `MR8=5` (`0x29050540`) | `39.9562-39.9998` |
| **Regime A** (fail-closed neg ctrl) | `0` | `0 B` | `116` Flash ICache misses (`263-352 us`) or `150 us` `CPU1` Flash+PSRAM | **Errors in 12 of 13 trials.** With flash misses: `500-527` (`B32`), `663-665` (`B64`). With `CPU1`: `255-737` (`B32`), `143-144` (`B64`) in the two flash boots, but `0` from RAM. With a PSRAM burst by `CPU0`: `638-640` (`B32`) | `39.6397-39.9988` |
| **Regime B** (IRAM-quiesced Flash XIP) | **`0`** | `0 B` | Outer loop in Flash XIP (`0x42008774`), `CPU1` parked (`0.09-2.3 us`), `SPI0`/`EXTMEM` idle (`32` polls), `RSIL 15` | **`60/60` (`150 MiB`: `B32`/`B64`, `1M`/`4M`) `0` guard err, `0` interior width err, `icm=ica=dfm=dpm=0`** | **`39.9989-39.9998`** |
| **Regime C** (Hybrid SRAM->OPI-PSRAM) | **`0`** | **`16-32 KiB`** (`409.6-819.2 us`) | **LIVE `150 us` `CPU1` Flash+PSRAM burst AND `116` Flash ICache misses AT `VSYNC=1`** | **`82/82` (`> 172 MiB`: `60` `C5` + `4` `C3` XIP + `18` `C1`) `lbad=0, sbad=0, tbad=0`, seam `20/10/40/80` (`16/16` seam-drop neg caught)** | **`39.9883-39.9998`** |
| **Regime C4** (honest physical cliff) | `0` | `8-32 KiB` | `550 us` (`8K`/`16K`) or `1,000 us` (`32K`) `CPU1` burst outlasting lead-in | **SRAM prefix clean (`lbad=0, sbad=0`), PSRAM tail honestly fails (`tbad=240..1815`); `32K @ 550 us` passes `0/0/0`** | `39.6322-39.9991` |

## Side-by-Side Graphics & Display Throughput: SRAM `PIE` vs OPI PSRAM Double Buffers vs Physical `CO5300` 4-Wire QSPI

Measured on real boards, from RAM and in two flash boots each: `s3_gfx_amoled18` in the build before the current one on `Waveshare ESP32-S3-Touch-AMOLED-1.8`, and `s3_toolkit_stress` on `XIAO ESP32-S3`:

### 1. In-Memory Internal-SRAM `PIE` 128-Bit SIMD vs Scalar C99 (`240 MHz`, `8 x 368 x 32 = 94,208` px)

| Kernel (`94,208` px, 16B aligned SRAM) | Scalar (`MPix/s`) | **PIE (`MPix/s`)** | **Speedup (`pie / sc`)** | Projected `368x448` (`ms`) | Exactness |
|---|---:|---:|---:|---:|---|
| `fill` (`ee.vst.128.ip`) | `117.39` | **`900.94`** | **`7.675x`** | `0.183` | Bit-exact (`mism=0`) |
| `bswap16` (`ee.vunzip.8`+`ee.vzip.8`) | `34.27` | **`540.80`** | **`15.781x`** | `0.305` | Bit-exact (`mism=0`) |
| `blit_opaque` (`ee.vld/vst.128.ip`) | `59.20` | **`416.85`** | **`7.041x`** | `0.395` | Bit-exact (`mism=0`) |
| `blit_colorkey` (branchless PIE) | `46.18` | **`183.18`** | **`3.967x`** | `0.900` | Bit-exact (`mism=0`) |
| `blend50` (exact 16b PIE) | `18.36` | **`115.43`** | **`6.288x`** | `1.428` | Bit-exact + 1-LSB mut caught |
| Full `368x448` game scene (SRAM only) | - | **`34.96`** | - | **`4.716` (`212.04 FPS`)** | Tilemap + 8 sprites + HUD + text + PIE `bswap16` |

### 2. Full-Frame `8 MiB` OPI PSRAM Double Buffers (`80 MHz DDR`, `240 MHz` S3, no display wire)

| Resolution (Frame Bytes) | Render Path into Full PSRAM Double Buffers | Scalar (`ms` / `FPS`) | PIE Total incl. Writeback (`ms` / `FPS`) | Speedup (`sc / pie`) | Exact PSRAM CRC-32C |
|---|---|---:|---:|---:|---|
| `320x480` (`307,200 B`) | Direct multi-layer to PSRAM (`32 KiB` DCache thrash) | `19.346` (`51.69`) | `19.087` (`52.39`) | `1.014x` | `0x22647ae3` (`mism=0`) |
| `320x480` (`307,200 B`) | 16-row SRAM strip -> full PSRAM commit | `15.535` (`64.37`) | **`13.523` (`73.95`)** | **`1.149x`** (`1.431x` vs direct sc) | `0x22647ae3` (`mism=0`) |
| `368x448` (`329,728 B`) | Direct multi-layer to PSRAM (`32 KiB` DCache thrash) | `20.754` (`48.18`) | `20.428` (`48.95`) | `1.016x` | `0xb5b075ef` (`mism=0`) |
| `368x448` (`329,728 B`) | 16-row SRAM strip -> full PSRAM commit | `16.592` (`60.27`) | **`14.356` (`69.66`)** | **`1.156x`** (`1.446x` vs direct sc) | `0xb5b075ef` (`mism=0`) |

### 3. True Physical 4-Wire `CO5300` QSPI Wire (`GPSPI2 + GDMA`, `PLL_CLK_80M`, `368x448` = `329,728 B`/frame)

Electrical/GDMA verified with the build before the current one across `1,044` QSPI DMA transfers/boot (`0` GDMA errors, `seq_crc == ovl_crc == 0xe2d305eb`, `1,728/1,728` audio SPSC samples, `0` underruns/overruns, `6/6` live `I2C0` slaves: `CST820` `0x15` `0x000241b7`, `ES8311` `0x18` `0x00831101`, `TCA9554` `0x20`, `AXP2101` `0x34` `0x4A`, `PCF85063` `0x51`, `QMI8658` `0x6B` `0x05`, `0x55` NACK neg control; OLED `DISPOFF` + `SLPIN` thermal cure before `DONE`; **no camera/eye inspection of glass**):

| QSPI Clock | Single-Core Seq (`us` -> `FPS`) | **Dual-Core Overlapped Ping-Pong (`us` -> `FPS`)** | CPU0 Wait (`us`) | **Physical Wire (`MB/s` / `%` ceiling)** | **`64x64` Dirty-Rect (`FPS`)** | **`128x128` Dirty-Rect (`FPS`)** |
|---|---:|---:|---:|---:|---:|---:|
| **`20 MHz`** | `37,895` -> `26.39` | **`33,177` -> `30.14`** (`+14.2%`) | `1` | **`9.938`** (`99.38%` of `10`) | `1,154` | `297` |
| **`40 MHz`** | `21,352` -> `46.83` | **`16,632` -> `60.13`** (`+28.4%`) | `1` | **`19.825`** (`99.13%` of `20`) | `2,210` | `580` |
| **`80 MHz`** | `13,078` -> `76.46` | **`8,361` -> `119.60`** (**`+56.4%`**) | `1` | **`39.436`** (**`98.59%` of `40`**) | `4,074` | `1,108` |

## Classic `ESP32 LX6` 8-Bit `DAC1` + Level-2 ASM ISR (`dac_audio`)

Verified from RAM and in two flash boots after a hard reset on a classic ESP32 board (`ESP32-D0WD-V3`, `160 MHz` PLL): `16 kHz` `4,000` ISR firings (`15,999.6 Hz` via `CCOUNT`, which includes starting and stopping, `0` underruns, `4,512` CPU1 SPSC samples, `512/512` live `RTC_IO_PAD_DAC1[26:19]` readbacks matching synth CRC `0x1d9c41f0`, `0` mismatches); `8 kHz` `1,000` firings (`7,999.7 Hz`, `0` underruns); fail-closed muted control (`512/512` strictly `0x80`, `mute_non_mid=0`, CRC `0x09a88306 != 0x1d9c41f0`); live `SAR ADC1 CH5` (`1,601..1,614` with weak internal `RUE|RDE` mid-rail bias); `I2C0` `112/112` NACKs (`0` timeouts); `EBM1` `593 B` + 1-bit CRC mutant rejected. Register readback verified; no oscilloscope/speaker check on `GPIO25`.

## Simultaneous 3-Channel GDMA Stress & Other Verified Pillars

* **Concurrent 3-GDMA Stress (`toolkit_stress`, S3 and C3):** One continuous `~82-84 ms` window with zero mid-run global GDMA resets (`29,058` 3-DMA+IRQ hits S3; `8,365` RAM / `9,574-9,575` flash C3): `CH0 GPSPI2` `40 MHz` full-duplex + `CH1 I2S0` `16 kHz` + `CH2 APB_SARADC` `50 kS/s` `4,096/4,096` + `TG0/T0` `1 kHz` IRQ + HW `AES-256`/`SHA-256` + `TWAI 1M` + `RMT 40M` + S3 `MCPWM0 50 Hz CAP0` (`0`-tick jitter) + `MR8=5` (`0x29050540`, verified persisted into `boot2`) / C3 `UART1 2 Mbps` + `I2C0 400 kHz` (`0` collisions).
* **PIE Q15 FFT, RMT & MCPWM0 (`dsp_rmt`, S3 and C3):** S3 `N=256` `61.51 us` (`6.828x`), `N=1024` `252.82 us` (`7.905x`), cross-ISA bit-identical `0xdabd15bf`; dual-core live `ADC -> SPSC -> PIE FFT`; `RMT` `1 MHz` NEC / `40 MHz` WS2812B; `MCPWM0` `50 Hz` servo + `20 kHz` `1.0 us` dead-time H-bridge (`0` overlaps); `dsp_rmt_all_ok=1`.
* **HW Crypto, RF-Free TRNG, Industrial Buses & RTC Persistence (`sec_bus`, S3 and C3):** HW `AES-256-CTR` `12.887 MB/s` (`24.68x`) S3 / `10.880 MB/s` (`33.71x` flash, `33.33x` RAM) C3 (FIPS-197 C.3 KATs); HW `SHA-256` `38.334 MB/s` (`12.02x`) S3 / `19.93 MB/s` flash (`10.58x`) and `19.12 MB/s` RAM (`10.05x`) C3 (FIPS-180-4); RF-free `TRNG` health check (**not** NIST SP 800-90B or FIPS 140-3 certified); `TWAI` `500k`/`1M`, `GPSPI2` `40 MHz`, `UART1` `2 Mbps`, `RTC_FAST_MEM` warm-reset persistence (`RTC_PHASE1_WARM_RESET=1` -> `rst:0xc` `RTC_SW_CPU_RST` -> `boot_seq 1->2` on both boots of S3 and C3).
* **GFX Bench & C3 Audio/I2C (`gfx_bench` on the S3, `audio_i2c` on the C3):** S3 PIE exactness (`fill` `4.939x`, `blit` `5.069x`, `blend50` `5.668x`, `gfx_neg_caught=1`) + `I2S0` + `I2C0` `112/112` NACKs + `tx_touched=0`; C3 `c3_gfx_crc=0x6e8cf0ea`, `synth_crc=0xc20dc191`, `SDM` + `I2S0/GDMA` + `I2C0` `112/112` NACKs + `tx_touched=0`.
* **Startup & Core Instrumentation (`starter`, `instrument`):** all twelve images ran, from RAM and from flash, on S3, C3 and classic ESP32: `uptime_ms` `1000/2000`, and `cpu1_ping=1` on the dual-core S3 and classic ESP32.

## Accelerator suite (`accel_suite`, L3 and L4)

One XIAO ESP32-S3 (240 MHz), one ESP32-C3 and one classic ESP32 (both 160 MHz), each with one RAM run and two flash boots after a hard reset. Ranges cover all runs. The ESP32-S3 has since got a faster encoder and send path: see [lossless capture](USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3).

| Measurement | ESP32-S3 | ESP32-C3 | Classic ESP32 |
|---|---|---|---|
| Sample predictor, cycles per sample | 15.043 -> 2.373 (`6.34x`, PIE SIMD) | 17.8-19.3 -> 14.8-15.8 (`1.13-1.31x`, C) | 16.049 -> 12.879 (`1.25x`, C) |
| Whole lossless encoder, cycles per sample | 74.4 -> 63.0 (`1.18x`) | 71.3-71.6 -> 66.8-69.3 (`1.03-1.07x`) | 80.4 -> 77.9 (`1.03x`) |
| Four test streams, 4,096 bytes raw | 2,934 | 2,981-2,982 | 2,934 |
| Sending them, raw -> compressed beforehand | 19.8-20.2 -> 16.8-17.7 ms (USB) | 7.6-8.1 -> 5.6-5.9 ms (USB) | 365 -> 264 ms (UART 115200) |
| Interrupt to the other core and back, 1,000 times | median 0.467-0.475, max 0.475-0.483 us | one core | median 0.894, max 0.950 us |
| Two cores, 100,000 atomic increments each | 200,000, none lost | one core | 200,000, none lost |
| The same without atomics (control) | 100,000 lost | one core | 100,000 lost |
| Same checksum work on one core -> two | 62.0 -> 31.3 ms (`1.982x`) | one core | 74.2 -> 37.1 ms (`1.9996x`) |
| RSA-2048, software -> hardware | 1,402 -> 162.9 ms (`8.6x`) | 3,287 -> 162.9 ms (`20.2x`) | 2,816 -> 114.9 ms (`24.5x`) |
| RSA-2048 hardware including key setup | 178.5 ms | 184.3 ms | 143.8 ms |
| RSA-2048 with exponent 65537 | 10.2 -> 1.04 ms, 16.7 ms with setup | 23.8-23.9 -> 1.06 ms, 22.5 ms with setup | 20.5 -> 114.9 ms, software is faster |

* **USB times depend on the PC.** On another PC the build before, with the same code, took the S3 8.1-8.4 -> 6.4-6.7 ms.
* **Codec:** the predictor is only a small part of the encoder. The scalar bit writer takes most of the time, so the whole encoder runs only 18% faster. All four streams decode exactly, including one that jumps between -32,768 and 32,767. A predictor that wraps at 16 bits is caught.
* **Two cores on the classic ESP32:** each core fetches its code from an SRAM bank of its own. From one bank this assembly routine still reaches 1.97x, and the C version of the same work only 1.11x: see [two cores at full speed](TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank).
* **RSA:** the software side is plain C with Montgomery multiplication and simple square-and-multiply, so a tuned library would narrow the gap. Hardware and software results match each other and Python's `pow()`. A one-bit change in the modulus or exponent is caught.
* **Pulse counter (S3 and classic ESP32):** 4x quadrature counts 400, 0, -400 and 0. The threshold interrupt fires once at 100 and not at 99. The 5 us glitch filter removes 100 of 100 short pulses and keeps 100 of 100 long ones. The signals are looped back inside the chip, so this says nothing about cables or encoders.

## Vector DSP kernels (`pie_dsp_bench`, L3 and L4)

One XIAO ESP32-S3 at 240 MHz. One RAM run and two flash boots after a hard reset gave the same cycle counts:

| Kernel | Plain C | Vector instructions | Speedup |
|---|---:|---:|---:|
| Dot product of 1,024 samples | 11.04 cycles per sample | 0.376 | `29.4x` |
| FIR filter, 64 taps, 256 outputs | 11.59 cycles per tap | 0.194 | `59.6x` |
| Squared magnitude of 512 complex samples | 8.05 cycles per sample | 2.21 | `3.6x` |
| Window over 1,024 samples | 16.03 cycles per sample | 0.673 | `23.8x` |

Both versions give the same results bit for bit, also at the limits of the number range, and a changed input value is noticed. "Plain C" is the reference in `dsp/pie_kernels_c99.c`, built with `-O2` into the same image.

**The FIR filter with other lengths,** in cycles per sample, for blocks of 256:

| Taps | Plain C | `ebm_pie_fir_q15()` | `ebm_pie_fir_run()`, with a table that is made once |
|---:|---:|---:|---:|
| 8 | 123.6 | 3.94 | 3.41 |
| 16 | 211.8 | 5.16 | 4.54 |
| 32 | 388.0 | 7.60 | 6.79 |
| 64 | 740.1 | 12.47 | 11.29 |
| 65 | 750.9 | 79.2 | 11.29 |
| 128 | 1,444 | 76.1 | 21.2 |
| 256 | 2,852 | 107.6 | 39.2 |
| 504 | 5,580 | 167.1 | 73.9 |

With 64 taps, it is [about 5.4 times as fast as Espressif's esp-dsp](#a-filter-and-usb-for-60-s-beside-esp-idf-l3), even if that is tuned well. Above 64 taps, `ebm_pie_fir_q15()` still computes one result at a time. [How to use both](TOOLKIT_GUIDE.md#9-vector-dsp-kernels-on-the-esp32-s3-dsppie_kernelsh-apppie_dsp_bench)

The same program also runs the filter 2,049 times with random and extreme values: 1 to 504 taps, blocks of 1 to 64 results, buffers at every even address, and results written over the input. Each time, it gave exactly the results of plain C and changed nothing beside them.

## A filter and USB for 60 s, beside ESP-IDF (L3)

Two programs make the same 16-bit samples, filter them with the same 64 taps and send every result to the PC for 60 s. One uses esp-metal, the other ESP-IDF with esp-dsp 1.8.2 and `esp_tinyusb` 3.0.1. To test USB alone, they also sent the samples without the filter. **[Both programs are in this repository, with the steps to run them yourself](../examples/bench_fir64_usb/).**

**The PC calculated every sample again, and none was wrong or missing:** not in the 12 recordings with the filter (302,563,328 samples), and not in the 12 of USB alone (302,536,704 samples).

**With ESP-IDF tuned well, the filter of esp-metal is still about 5.4 times as fast as esp-dsp, and both are about even over USB.** Each speed is the mean of two passes:

| | esp-metal | ESP-IDF, tuned | ESP-IDF, usual way |
|---|---:|---:|---:|
| Filter alone on one core, cycles per sample | 11.2 | 60.7 | 84.4 |
| Filter alone on both cores | 5.5 | 32.1 | 44.2 |
| Filter and USB Serial/JTAG, samples per second | 467,868 | 452,286 with its own driver, 467,690 with an interrupt of our own | 126,738 |
| Filter and USB OTG, samples per second | 507,047 | 477,220 with TinyUSB | not measured |
| Time left on the core that filters | 93% | 84% | 89%, with a quarter of the samples |
| Time left on the core that sends, Serial/JTAG | 93% | 52% with its own driver, 91% with our interrupt | 94% |
| Time left on the core that sends, OTG | 99% | 99% | not measured |
| Image, Serial/JTAG and OTG | 13,872 and 17,904 bytes | 82,144 and 103,456 bytes | in the same image |
| RAM with stacks and heap, Serial/JTAG and OTG | 79 and 91 KB | about 165 and 190 KB | about 166 KB |
| Build from scratch, and after a change in one file | 1.1 and 1.1 s | 31 and 3.2 s | in the same build |

* **The filter of esp-metal works on eight results at once,** and esp-dsp on one. For that, it needs a table of 1,440 bytes for each core. This compares two filters, not two SDKs: the same method would also work in a program with ESP-IDF. Our file cannot simply be linked into one, though, because its functions are called in another way (CALL0).
* **USB is the limit here, not the filter.** That is why both programs send about as many samples. The faster filter leaves more time on its core.
* **"Time left" means more with ESP-IDF.** Other tasks can use it right away. In esp-metal the core waits in a loop, and your program has to do its other work there by itself.
* **Over USB OTG,** esp-metal sends 6% more than TinyUSB, and both leave 99% of the core. In both, DMA moves the data.
* **The usual way** is one call of esp-dsp and ESP-IDF's own USB driver with a large buffer. One thing in it is not usual: its data is already in the better place in memory. With ordinary static arrays, an earlier build needed 114 cycles per sample.
* **The version of ESP-IDF:** v6.2 had not been released when we measured. This was a development version from July 2026, commit `25fe69f9`. The release v6.1.1 was just as fast in 7 tests of 5 s over Serial/JTAG.
* **The image of ESP-IDF** for Serial/JTAG can send in three ways. With only one of them, it has 78,656 to 80,624 bytes.
* **Build times** are the middle ones of five, in turns, on another Linux computer with 12 cores that had other work to do as well. ESP-IDF builds on all cores, esp-metal on one.

**Four changes made ESP-IDF that fast:** 16 filters in turns, a block of memory for each core, a transmit buffer of 61 bytes, and 8 KB at a time for TinyUSB. [What each of them does, and where it is in the code](../examples/bench_fir64_usb/README.md#what-makes-esp-idf-fast)

**Two earlier series,** one of them with esp-metal v0.2.0, came within 1.5% of each speed of ESP-IDF and of USB. esp-metal still had its old filter there, with about 62 cycles per sample on one core and 31.5 on both. There too, every sample was right: 605,157,376 in 24 recordings with the filter, and 605,234,176 in 24 of USB alone. The series with v0.2.0 also ran on a second board of the same kind, on the same PC. Only OTG was a bit slower there, with 1,012 instead of 1,024 KB per second.

**A correction:** earlier versions of this page gave 80 to 81% of time left for esp-metal over USB OTG. That was too low, because the program missed a part of its own waiting. In truth, it was about 94%. Since then, its driver has changed. So the tests over USB OTG ran again, later than the others, on the same board and PC.

What this does not show:

* **Other boards and PCs.** It was one XIAO ESP32-S3 at 240 MHz on one Linux PC with an AMD 500 series USB controller. Elsewhere, ESP-IDF's driver [can lose less or nothing](USB_THROUGHPUT.md#is-63-bytes-ever-slower).
* **A live signal.** The samples come from a generator that can wait. In the series with v0.2.0, over Serial/JTAG, this PC once did not collect anything for 71 ms. Nothing was lost, but an ADC at the same rate would have needed a buffer of 66 KB.
* **Differences of 1 to 3%.** From one build to the next, the filter with esp-dsp moved by 4%, depending on where the code ended up.
* **What the compilers add.** Each side had its own, GCC 14.4.0 and 16.1.0, both with `-O2`.

These are the images that ran. Built with the steps in the example, they come out the same, byte for byte:

| Image | SHA-256 |
|---|---|
| esp-metal, USB Serial/JTAG | `0c2a22c53bb406b39013d9f897e611bb797ae3157e16e9d36fb39f586cc6ffb0` |
| esp-metal, USB OTG | `8d3296ab3888db5add7f0f818487017b138d10b57110c7276a10df4e3af51eb9` |
| ESP-IDF, USB Serial/JTAG | `b11e5746c20699b4a1d0d0018663e7b85d060cb8c56bfa7a92822fcb006f4733` |
| ESP-IDF, USB OTG | `1a4e102cffeb0de1ef287638e466c8f3c40a5ddb9a30d55297c8cb7e35c4a1e0` |

## Two coding agents and one task (v0.2.0)

Two agents with the same model got the same task for a XIAO ESP32-S3: sample a pin 50,000 times per second in millivolts, filter that with 32 taps, run PWM on another pin, and send everything to the PC for 10 s without a loss. A had ESP-IDF, PlatformIO and Python. B had these too, and the archive of v0.2.0 with its MCP server. **Both passed the check on the real board.**

| | A | B, with esp-metal |
|---|---:|---:|
| Input tokens, new ones | 99,269 | 85,115 |
| Input tokens, with those from the cache | 1,049,739 | 364,452 |
| Output tokens | 37,328 | 14,688 |
| Requests | 18 | 17 |
| From the start to the passed check | 466 s | 235 s |
| Builds, and how many failed | 5, 1 | 2, 1 |
| Runs on the board | 4 | 1 |
| Program | 132,112 bytes | 10,768 bytes |
| Clean build | 17.5 s | 0.67 s |

**This does not show that esp-metal saves tokens.** It is one run each. In an earlier pair, with the same task but two checks fewer, it was the other way round: A needed 44,248 new input tokens, and B 95,585. Our goal was to halve that for B. It became 11% less, and even that can be chance: between two earlier pairs, B had changed by 13%.

* **Why A needed four runs:** with a program in RAM, ESP-IDF leaves its source of random numbers on, and that pulls the pins of the ADC to about 1.1 V. This A looked for the reason and called `bootloader_random_disable()`. In the earlier pair, the readings of A were wrong for the same reason, but our check missed it. So that A never had to solve this. With a program in flash, it might not come up at all, but nobody has tried that.
* **What held B up:** it read long files to find three things that are now a call or a command: [a pull-up for an ADC pin](../baremetal/drivers/ebm_adc.h), [loading a program for your own script](../bench/README.md#load-an-image-for-a-program-of-your-own), and a compiler that was installed but not on the `PATH`. Nobody has measured yet what that saves.
* **The times depend on the model's service, too.** A waited 79 s for its first answer, and one request of B was repeated after 23 s.

## Software radio with a computed signal (`sdr_dsp_bench`, L3 and L4)

**No radio is involved.** The chip computes an FM station at 8 or 16 million I/Q samples per second, filters it down to a lower rate and sends it over USB. One XIAO ESP32-S3, one XIAO ESP32-C5 and one ESP32-C3 did that once from RAM and after two hard resets from flash, the S3 after six. The filter gave exactly the results of a PC, and no sample went missing without being counted.

| Samples per second | ESP32-S3 | ESP32-C5 | ESP32-C3 |
|---|---|---|---|
| Highest rate in real time without a loss | **400,000** | 250,000 | 100,000, only from 8 MS/s |
| The next rate that was tried | 500,000: 6% lost | 400,000: 26 to 27% lost | 250,000 from 8 MS/s: 6 to 7% lost |
| As fast as the PC takes them | up to 465,100 | up to 312,800 | up to 283,500 |
| Cycles per input sample, 16 MS/s to 250,000 | 4.7 with vector instructions, 13.9 in plain C | 12.8 | 13.4 |

* **400,000 per second on the S3:** 14 of 14 captures of one second lost nothing, and neither did 72 of 72 with a test build that only repeats this rate. It takes 811 KB per second over USB, and the S3 reached 943.
* **The C3 is too slow for 16 MS/s.** That takes at least 215 million cycles per second, and it has 160 million.
* **Losses are counted.** In one test the PC stopped reading for 9.5 seconds. 251 blocks arrived and the board reported 2,382 lost ones, which matches the PC's clock.
* **The rates depend on the PC.** The S3 and the C3 were on one PC, the C5 was on another behind a USB 2.0 hub.
* **Harmonics:** the program also checks [harmonic_sdr.h](../baremetal/dsp/harmonic_sdr.h), which plans how to receive through harmonics of a mixer. That is arithmetic only. How strong its harmonics are is a placeholder there. On the ESP32-C5 that was measured since, and [nothing came in through any of them](C5_RADIO.md#harmonics).
* **On to other programs:** [sdr_bridge.py](../host/sdr_bridge.py) passed the samples of the S3 on to a test client of our own. The client changed frequency, sample rate, gain and crystal correction, and each time it found the station where it had to be. In three runs right after one another, none of 676,914 samples was missing. The board does not restart when the bridge opens the port.
* **Not shown:** that this program can receive anything, and that the bridge works with SDR++ or GQRX. For a real receiver, see the next section. The two images for the ESP32-C6 have not run.

## The receiver of the ESP32-C5 (`live_sdr`, `c5_iq_probe` and `rf_rx`, L3)

One XIAO ESP32-C5, from RAM only. In all 20 streams of one session, with up to 1.92 million samples per second, no frame was lost. It tunes from 2096 to 2826 MHz and from 4730 to 6364 MHz. Signals from outside came in at 17 frequencies from 2120 to 2600.55 MHz, where LTE, 5G, Bluetooth and Wi-Fi were decoded, and at 5220 and 5745 MHz. All measurements, the limits, and where its driver comes from are in [C5_RADIO.md](C5_RADIO.md).

## Motion and breathing with computed signals (`rf_sense`, L3 and L4)

One XIAO ESP32-S3, one XIAO ESP32-C5, one ESP32-C3 and one classic ESP32, each with one RAM run and two flash boots after a hard reset. The program computes five signals and checks what it makes of them: an empty room, somebody breathing, a walk, a burst, and a control in which only the lowest bit flips. **All 12 runs gave exactly the results of a PC,** without a breathing rate where nobody breathes.

| Time per frame of 64 subcarriers | Average | Longest |
|---|---:|---:|
| ESP32-S3 with vector instructions | 97 us | 236 us |
| ESP32-S3 in plain C | 142 us | 624 us |
| ESP32-C5 | 144 us | 574 us |
| Classic ESP32 | 240 us | 1,073 us |
| ESP32-C3 | 270 to 279 us | 1,006 to 1,026 us |

* **Live from an ADC pin:** on the S3, the C3 and the classic ESP32, two reports per second arrived without a gap, for 12 seconds and after a new start for 4 more. Nothing was connected, and they never reported motion or breathing.
* **Not shown: that it senses anything in a real room.** It is also open whether the classic ESP32 really measures its pin, GPIO34. It always read 0, and a wrong input would read 0 as well.
* **In the browser:** [web/sense.html](../web/sense.html) in Chrome on Linux, with the XIAO ESP32-S3. A script pressed **Connect board**, **Start**, **Stop**, **Start** again and **Disconnect**. 40 reports came in 20.0 seconds, and none was missing. The board does not restart when Chrome opens the port.
* **Not tried yet:** the page with other boards or on Windows and macOS, and the [ESP-IDF example](../examples/csi_streamer/), which has only been built. The two images for the ESP32-C6 have not run.

## Comparing clocks (`rx_timing`, L3 and L4)

One XIAO ESP32-S3, one ESP32-C3 and one XIAO ESP32-C5, each with one RAM run and two flash boots after a USB reset. The program counts three clocks of the chip for 100 ms and then 256 frames of USB, and checks its arithmetic with five computed recordings. It uses no radio. **All nine runs passed, and the five recordings gave exactly the results of a PC.**

| | ESP32-S3 | ESP32-C3 | ESP32-C5 |
|---|---:|---:|---:|
| CPU cycles for each tick of the 16 MHz timer | 15.00 | 10.00 | 15.00 |
| Ticks of the 40 MHz timer for each of the 16 MHz timer | 2.50 | 2.50 | 2.50 |
| The board's crystal is faster than the USB clock of the PC by | 1.5 to 2.4 ppm | 2.4 to 2.9 ppm | 25.9 to 26.1 ppm |

* **The last row compares two clocks, and either can be wrong.** Against LTE cells, the crystal of this C5 was only 5 to 8 ppm fast in the same night. So most of its 26 ppm come from that PC. The S3 and the C3 were on another one.
* The two images for the ESP32-C6 have not run.

## ESP32-C5 bring-up (`bringup`, L3 and L4)

One Seeed XIAO ESP32-C5, chip revision 1.0. One RAM run and two flash boots after a hard reset gave the same results:

* The CPU runs at 240.006 to 240.007 MHz, measured against USB frames. The start-up code always starts the PLL itself. In a separate test the PLL was switched off completely first. It came back at the right speed in 5 of 5 rounds.
* 8 MiB of flash and 8 MiB of quad PSRAM are identified. Eight PSRAM words spread across the whole range read back correctly. The rest is untested.
* Code runs from mapped flash at offset `0x2000` without ROM calls, checked by a CRC and a one-bit control.
* GPIO read-back passes. The SAR ADC, battery sense and temperature sensor give plausible readings, not checked against a reference. The ADC now has the start value that the factory stored, so a pulled-down pin reads 6 to 17 instead of about 1,990. An I2C scan of 112 addresses finishes, with nothing attached.

## The templates for games, graphics and sound (L3)

The images that `scripts/new_app.sh` and `make` give for `game_2d`, `gfx_display` and `synth_audio`. They ran from RAM on two XIAO ESP32-S3, an ESP32-C3 and a classic ESP32, with nothing connected to the pins. So this shows neither a picture on a display, nor touch, nor how it sounds, nor a start from flash. The flash was the same before and after every run, by the checksum that the chip computes of it.

| Image | SHA-256 | Seconds | Result |
|---|---|---:|---|
| `game_2d`, S3 | `2f8f9089445697afc0765d5e3bea4df6b32ab0ce1686a5fc88b7137a4e596e4f` | 30 | 761 to 762 pictures per second, 1.31 ms each. 0 errors, checksum `ad094e00` |
| `gfx_display`, S3 | `5f54d4dc916be6223d9015ad91d353b99baa6fe5f19173acd0e3a82916dc1fb1` | 30 | 516 to 536 pictures per second, 1.86 to 1.93 ms each. 0 errors, checksum `53b8d775` |
| `synth_audio`, S3 | `14c4f5b9ce4afb7ddec7d3782dfef569c9524eabfc8d771c207c77c05f493512` | 60 | 1% of the CPU |
| `synth_audio`, C3 | `080c837c8fcc85fb57c3fba0b82d9c6caee45db961a25e7d6840e7b4478879ee` | 60 | 2% of the CPU |
| `synth_audio`, ESP32 | `6490decec3f24f711d9e5af7b395b8fb299bef354dea2243bfe91bc1cdb53525` | 90 | 3% of the CPU |

* **Pictures:** they have 368 x 448 pixels and were only drawn. The checksum is that of the first picture, and plain C on a PC gives the same. The speeds leave out the first second, in which it is computed.
* **Sound:** versions that also print the driver's counters ran on all three chips. No block came late on S3 and C3. On the classic ESP32, one sample was missing at the very start, and none of the 959,489 after it.
* **Without a PC:** on S3 and C3 the programs were loaded with `esptool`, and the port stayed closed for 15 s. They went on, and the start-up text arrived complete once it was opened. They also went on when something opened the port for only 20 ms, but that can take the text away. In all these cases, the longest time between two blocks of sound was 7.987 ms, which is the length of one. A version of `gfx_display` with the largest possible number of errors also went on when the PC left after 3 s: at most 2.05 ms passed from one picture to the next.
* **Rates:** S3 and C3 play 16,026 samples per second and not 16,000, as computed, so the notes are 3 cents too high. The classic ESP32 plays 16,000. By the clock of the PC it was 16,000.4, because the crystal of this board is 23 ppm fast.
* **Keys while interrupts run, on the classic ESP32:** by Espressif's list of errors, an interrupt that hits a read of the serial port can make the count of the waiting bytes one too low (UART-3.17) or stop the whole chip (CPU-3.21). `try_get()` avoids both in the way that Espressif advises. In a small test program, it read 4,000,000 bytes at 115,200 baud beside 100,000 interrupts per second, each of them once and in order. **We have never seen either error,** not even in the version before: it read 1,000,000 bytes in the same test without a mistake.

## ADC and PWM to call (L3)

[adc_pwm_main.c](../bench/firmware/adc_pwm_main.c) calls every function in [ebm_adc.h](../baremetal/drivers/ebm_adc.h) and [ebm_pwm.h](../baremetal/drivers/ebm_pwm.h) and checks what comes of it. It ran from RAM on a XIAO ESP32-S3, an ESP32-C3 and a classic ESP32 (ESP32-D0WD-V3), once each and with nothing connected to the pins. Every check was right. The flash was the same before and after, by the checksum that the chip computes of it. How to build these images is at the top of the program.

| Image | SHA-256 | Checks |
|---|---|---:|
| `adc_pwm_main`, S3 | `bc19910b849396c58c2bd43fb0954b272e7196b38932e9aee69d098b59ed229f` | 65 |
| `adc_pwm_main`, C3 | `da276a6d84daa1f23061a208ef3f83151868a79593b76b9fe8afadba36aca1f5` | 53 |
| `adc_pwm_main`, ESP32 | `991de446d9c038f82c5293b91404d545d0e051066e4c2e8f5154c68bbeaf6ba2` | 37 |

| | ESP32-S3 | ESP32-C3 | Classic ESP32 |
|---|---|---|---|
| Time for one reading | 7.7 us, and 7.3 us in an earlier build | 23.7 us | 8.9 us |
| How far 1,000 raw readings of one voltage are apart | 18 | 12 | 8 |
| One voltage in range 2 and in range 3 | 1,480 and 1,468 mV | 1,509 and 1,510 mV | 1,426 and 1,432 mV |
| An open pin with `ebm_adc_pull_up()` | 3,169 mV, the top of its range | 2,869 mV, the top of its range | not on this chip |
| Samples without a gap, in 10 s | 833,280, none missing | 833,280, none missing | not on this chip |

* **The right pin is read.** The chip's own weak resistors pulled one pin after the other to 3.3 V, and all others to 0 V. Each time, only that pin read high. That covers GPIO1 to 10 on the S3, GPIO0 to 4 on the C3, and GPIO32 and 33 on the classic ESP32. Its GPIO34 to 39 have no such resistors. Left open, they read 0 to 22, which does not show whether they are the right pins.
* **The pull-up shows without a wire that the ADC really measures.** With `ebm_adc_pull_up()`, every analog pin of S3 and C3 went to the top of the range, and already the first reading was high. It was the same during samples without a gap. There, a pull-up from before `ebm_adc_start()` had no effect, because that takes the resistor away.
* **An open pin has no voltage of its own.** It read 1 or 2 mV while the program kept sampling it, and 237 to 427 mV after a pause of 20 ms. When the pull-up was switched off and the program kept reading, the pin fell below 1,000 of 4,095 within 3.3 ms. After 1,250 samples without a gap, it was back at 1 or 2 mV.
* **No sample is missing.** The resistors moved the pin at random moments, timed by the CPU, and each step showed up at the sample that belongs to its time: 6,391 steps on the S3 and 6,432 on the C3 at 83,333 samples per second, and more at 50,000, 1,000 and 611. It was the same for 4 seconds beside I2S sound and pictures for an SPI display, and these two had no error either. A program that came too late was told so, and could start again.
* **PWM has the right frequency and duty.** The program watched the pins with the CPU's clock. From 10 to 200,000 Hz, the frequency was the one that `ebm_pwm_start()` returns, and the mean pulse was at most 30 ns off. 1 and 10 MHz were right as well. So were servo pulses of 1, 1.5 and 2 ms, and all channels at once with four frequencies.
* **A change comes with the next period, without a glitch.** For 2,000 periods, the duty jumped at random moments: 2,005 times on the S3, 2,025 on the C3 and 677 on the classic ESP32. Every pulse was complete, and had the duty that was set last before it began. Only changes in the last 2 us before a pulse were left out of this check.
* **On the classic ESP32, the next change has to wait.** At 1,000 Hz, the second and the third of three changes in a row took 2.0 ms each. Those are two periods. On S3 and C3 each took less than 1 us.
* **Not shown:** how exact the millivolts are, because nobody has compared them with a voltmeter. Ranges 0 and 1, except that they end where they should. How exact the frequency is, because one crystal clocks both the PWM and the CPU. Anything with a light, a servo or a motor, and a start from flash.

## SPI, UART, interrupts and timing to call (L3)

[spi_uart_irq_main.c](../bench/firmware/spi_uart_irq_main.c) calls every function in [ebm_spi.h](../baremetal/drivers/ebm_spi.h), [ebm_uart.h](../baremetal/drivers/ebm_uart.h), [ebm_irq.h](../baremetal/drivers/ebm_irq.h) and [ebm_probe.h](../baremetal/drivers/ebm_probe.h) and checks what comes of it. It ran from RAM on a XIAO ESP32-S3, an ESP32-C3 and a classic ESP32 (ESP32-D0WD-V3), once each, and once more on the S3 and C3 with nobody reading on the PC. Every check was right. Nothing was connected to the pins: the chip heard itself, or its CPU played the other side. **With a real SPI chip or another serial device, this is still L2.** The flash was the same before and after, by the checksum that the chip computes of it. How to build these images is at the top of the program.

| Image | SHA-256 | Checks |
|---|---|---:|
| `spi_uart_irq_main`, S3 | `4fe276b5f7af582d5b4d04bec2ac5bb6849e0a51012427027a9ba8f1fd3b3563` | 73 |
| `spi_uart_irq_main`, C3 | `54fee8cde959da658303a98dcb20113e4534b9fce653010c85484273ebd1ce85` | 72 |
| `spi_uart_irq_main`, ESP32 | `17b377afe69770392dbdcfe514ab06f167e8ddc920d2d6ba74095ddb993ad419` | 57 |

| `ebm_probe.h` | ESP32-S3 | ESP32-C3 | Classic ESP32 |
|---|---|---|---|
| `EBM_PROBE_BEGIN()` and `EBM_PROBE_END()` together: mean, longest | 41, 41 cycles | 36, 42 cycles | 52, 52 cycles |
| `EBM_PROBE_COUNT()`, `EBM_PROBE_GAUGE()`: mean | 7, 5 cycles | 6, 5 cycles | 8, 5 cycles |
| A line: bytes with its end, mean and longest | 55.4, 59 | 53.6, 58 | 52.2, 58 |
| `EBM_PROBE_EMIT()` with a line: mean, longest | 26.1, 26.3 us | 36.0, 37.5 us | 35.8, 37.3 us |
| Dropped of 100 lines, somebody reads | 10 | 10 | 3 |
| Dropped of 100 lines, nobody reads | 100, in 107 cycles each | 100, in 77 cycles each | not run. It cannot see that, and sends |
| What these lines add to a build without `-DEBM_PROBE` | 0 bytes | 0 bytes | 0 bytes |

The cycles move by a few from build to build. In the build before this one, a pair took 39 on the S3 and 50 on the classic ESP32.

| Calls of your function | ESP32-S3 | ESP32-C3 | Classic ESP32 |
|---|---|---|---|
| 10,000 calls, 10 us apart: how far off from the first to the last | 0 ns | 12 ns | 0 ns |
| 10 calls, 50 ms apart | 0 ns | 25 ns | 0 ns |
| What one call by the timer costs the program, if the function only notes the time | 183 cycles, 0.76 us | 140 cycles, 0.88 us | 196 cycles, 1.23 us |
| From the change of a pin to the function, 1,000 times | 1,237 to 1,241 ns | 975 ns | 2,443 ns |

* **Without `-DEBM_PROBE`, nothing is left of these lines.** A program with them and the same program without them gave the same image, byte for byte, in RAM and in flash on all three chips.
* **`EBM_PROBE_EMIT()` drops a line rather than wait.** The first ones are dropped even if somebody reads, because the text from the start-up has to go out first.
* **Your function does not disturb the program it interrupts.** For one second, it was called 50,000 times in the middle of a computation, and every result was right. On the S3 and the classic ESP32, that computation also needs the CPU's special registers for loops, sums and shifts.
* **No change of a pin was lost.** 1,000 pulses gave 1,000 calls for one direction and 2,000 for both, even with the shortest pulses that the CPU can make. It was the same for 20,000 changes on each of two pins at random moments, with the timer running as well.
* **Every byte of the serial port was right,** from 300 to 5,000,000 baud, and its time was at most 0.08% off. So were 50,000 bytes at 921,600 baud beside 50,000 interrupts per second. By Espressif's list of errors, an interrupt that hits the read of a byte can stop the whole classic ESP32 (CPU-3.21). We have not seen that happen, and the driver keeps interrupts away from that read. Another port, played by the CPU at 9,600 baud, sent and understood all 256 values.
* **`ebm_uart_flush()` returns when the last bit has left,** at all of these rates, and at most 20 us later.
* **If your program comes too late for the serial port, it gets no wrong bytes.** The chip keeps 128 and then writes over the oldest. The driver drops them all, `ebm_uart_lost()` counts it, and everything after that was right. That also held for 200 streams at 5,000,000 baud that were too late once or twice.
* **A new start of the port drops what was not fetched or sent yet,** in five cases with up to 127 unread and 120 unsent bytes. On the classic ESP32, that took up to 0.25 ms, because its unsent bytes have to run out first. They do so with the pin released.
* **SPI was right from 1 to 40 MHz,** with 1 to 2,000 bytes at a time. In all four modes, a chip that the CPU played at 78 kHz got 150 bytes and sent 150. 2,000 bytes at 40 MHz take 754 us on the S3 and 811 us on the C3, and 400 us of that are the bits themselves.
* **GPIO38 to 40 of the S3 are free once you use them.** A program in RAM starts with the chip driving all three, for an external USB part. Each of the three drivers lets go of its pin.
* **Not shown:** real SPI chips and serial devices, and long wires. How exact the rates are, because one crystal clocks the ports and the CPU. A start from flash, and more than one board of each kind.

## Starting after a real power-up

A USB reset is not a power-up: the always-on part of the chip keeps its settings. So the power of five boards was cut by hand, with [a test program](../bench/README.md#does-an-image-start-from-real-power-up) that starts the same way as the starter. The Heltec ran `heltec_park`. This was before the fixes below.

| Board | Without power | Result |
|---|---:|---|
| Heltec WiFi LoRa 32 V4.3 | 9 s | Started by itself, with all pins at their safe level |
| XIAO ESP32-S3, board A | 3 s | Started, and was heard at once |
| XIAO ESP32-S3, board B | 3 s | **Silent**, and again after a second unplugging |
| XIAO ESP32-C5 | 11 s | **Started, but silent on USB** |
| Classic ESP32 | 1 s | Does not count: 1 s is too short to prove a power loss on this chip |

Both causes are found and fixed:

* **ESP32-S3, too little core voltage:** both XIAO boards start with voltage setting 24 after power-up. The factory stores in the eFuses how much each chip needs at 240 MHz: 22 on board A, 27 on board B. The images never looked. They worked because the firmware before them had raised the voltage, and a USB reset keeps it. On board B only this setting decided: silent at 24, heard at 30, five starts in turn. Now the start-up code sets the stored value plus 3, as ESP-IDF does. At setting 24 the new starter is heard on board B and the old one is not, 2 of 2 each. On board A the old one stops at 1.13 V, and the new one starts from every setting down to 1.0 V.
* **ESP32-C3, the same gap:** the start-up code is fixed here too, although this board was not affected. It needs at least 22 and starts at 24. Other chips can need more. The classic ESP32 images have always raised their voltage.
* **ESP32-C5, a USB packet lost in a bus reset:** plugging in makes the PC reset the bus twice. A packet handed over in that time blocked the port for good. Now it is handed over once more. The old driver was silent after 15 of 15 bus resets, the new one after none of 15.

**One more trap on the ESP32-C5, with any firmware:** a USB reset at the wrong moment can stop it from starting anything from flash. Our images and the web console prevent that. [What happens, the test results, and how to get such a board back](../bench/README.md#when-an-esp32-c5-stops-starting-from-flash).

**Not shown yet:** no image with these fixes has been through a real power-up. On both XIAO ESP32-S3 boards they started from the power-up setting, and on board A also after a full chip reset. The images also leave the brown-out reset off, which ESP-IDF switches on. A dip in the supply could therefore stop them until the next reset.

## SX1262 receive-only driver (`sx1262_rx`, L3 and L4)

One Heltec WiFi LoRa 32 V4.3 (ESP32-S3R2 version), with one RAM run and two flash boots after a hard reset:

* The driver takes 7,102 bytes: 6,534 of code and 568 of zeroed RAM. The images around it are larger because they include the test app.
* 12,087 DMA transfers per run at 8 MHz, without an error.
* Six transmit commands and one transmit register write were refused before they reached the SPI bus. Both amplifier control pins read low at the start and the end.
* That covers our images only. Heltec's stock firmware transmits near 868 MHz by itself as soon as it starts: see [transmit protection](RF_EVIDENCE.md#transmit-protection).
* The 2 MiB quad PSRAM passed a full pattern test with no bad words, at 3.97 MB/s write and 3.66 MB/s read.

Radio results are in [RF_EVIDENCE.md](RF_EVIDENCE.md).

## One receiver for three chips (L3)

The test programs for [`ebm_radio.h`](RADIO.md), each run once from RAM. Afterwards, the chip's own checksum of its whole flash was the same as before. Only on the ESP32-C6 one entry was new: the calibration that its own firmware saves when it starts. What came in and what that shows is in [RADIO.md](RADIO.md#what-was-measured).

| Program | Board | Time | Checks of the transmitter, none failed |
|---|---|---:|---:|
| `radio_bringup_main.c` | XIAO ESP32-S3, first board | 42 s | 13,652 |
| `radio_samples_main.c` | XIAO ESP32-S3, first board | 181 s | 55,606 |
| `radio_bringup_main.c` | XIAO ESP32-S3, second board | 42 s | 13,652 |
| `radio_samples_main.c` | XIAO ESP32-S3, second board | 178 s | 55,287 |
| `radio_bringup_main.c` | XIAO ESP32-C6 | 59 s | 13,775 |
| `radio_samples_main.c` | XIAO ESP32-C6 | 111 s | 131,561 |
| `radio_c5_main.c` | XIAO ESP32-C5 | 17 s | 3,917 |

```text
fa9e0d24636c97108f62e73f419d4944e690554963881441eb660d848d14bcf7  radio_bringup_main.c, ESP32-S3
e3a576596d0782b102b64c96044f1b174f682ae9f7b9b297378efd6a7bb8cb48  radio_samples_main.c, ESP32-S3
1fc96a7fcf67c09adf61d72e8ae30b17a7b00c7af5c3f0d8748223a2660888aa  radio_bringup_main.c, ESP32-C6
35f13ee361951874168493c7b639fc98e02714e3651d4d81f031711eb94da4dc  radio_samples_main.c, ESP32-C6
2964a9637fcc2364c809e23f0d51be5c9618275c35b0b1ef97d80d8f4c2dd9af  radio_c5_main.c, ESP32-C5
```

Everything passed except for two points of the bring-up, and both times the program was too strict:

* **Second ESP32-S3, `pll=0`:** in one of 87 tries, the driver chose a setting of the oscillator five steps from the others. The lock held all the same. Instead of that, the program now checks on an ESP32-S3 whether the lock still holds after 5 ms.
* **ESP32-C6, `lines=0`:** an access point in the same room covered the line at 2440 MHz. The program no longer judges that line.

**Two of these five images still come out of the current files byte for byte:** `radio_samples_main.c` for the ESP32-S3 and `radio_c5_main.c`. The other three come from the build just before three small changes: the two in the bring-up program above, and the higher tier of two ESP32-C6 ranges in `c6_radio_backend.c`, which its run had shown. So the current bring-up program has only run on simulated chips.

**How busy the CPU is** at the tightest moment of each recording, on the ESP32-S3 at 240 MHz and on the ESP32-C6 at 160. The rest is free for the program. I and Q have this many bits each, so a sample is one byte with 4 bits, two with 8, and four with 10:

| | Converter to memory | ESP32-S3 | ESP32-C6 |
|---|---|---:|---:|
| Stream, 250 kS/s, 8 bits | 16 MS/s, filtered | 66% | 99.6% |
| Stream, 500 kS/s, 4 bits | 16 MS/s, filtered | 65% | 95% |
| Burst, 16 MS/s, 4 bits | 16 MB/s | 67% | 90% |
| Burst, 8 MS/s, 4 bits | 8 MB/s | 58% | 96% |
| Burst, 5.33 MS/s, 4 bits | 5.33 MB/s | 60% | 86% |
| Burst, 16 MS/s, 10 bits | 64 MB/s | 37% | 64% |
| Burst of 8,388,608 samples into the PSRAM, 16, 8 and 5.33 MS/s, 4 bits | 16, 8 and 5.33 MB/s | 69%, 58% and 66% | No PSRAM |

**On the ESP32-C5 the CPU takes every sample itself.** These are the cycles that were left between two looks at the tightest moment, after `service()` had taken as many as it may:

| | Cycles between two looks | For `service()` | Left in 8 blocks of 192 KiB |
|---|---:|---:|---:|
| 250 kS/s, 8 bits | 240 | 100 | 6 |
| 480 kS/s, 4 bits | 250 | 60 | 9 |
| 1.92 MS/s, 1 bit | 125 | 20 | 11 |

## Loading a board from Chrome

Four boards, loaded with Chrome 155 on Linux by [board_web.mjs](../tests/board_web.mjs), which presses the page's own buttons. The times are from the click to the running program. They are from before the page became an oscilloscope. The current page has since loaded programs into the RAM of all four, and into the flash of the S3 and the classic ESP32, about as fast. How the oscilloscope did is [described with it](BROWSER_SCOPE.md#how-it-was-tested).

| Board | Program | From RAM | To flash |
|---|---|---:|---:|
| Classic ESP32 (ESP32-D0WD-V3), three times | `mcp_rpc` from RAM, the example from [getting started](GETTING_STARTED.md) to flash | 1.9 to 2.3 s | 3.8 to 4.1 s |
| XIAO ESP32-S3 | the same, with the build before | 0.8 s | 1.6 s |
| XIAO ESP32-S3 | `instrument` | 0.7 s | 2.2 s |
| XIAO ESP32-S3 | `capture_stream` | 0.9 s | 1.8 s |
| ESP32-C3 | `mcp_rpc` | 0.7 s | 1.4 s |
| ESP32-C3 | `starter` | 0.6 s | 1.7 s |
| XIAO ESP32-C5 | `bringup` | 0.7 s | 1.5 s |

* **With `mcp_rpc`,** the temperature sensor, the ADC and the scope answered from the page.
* **`instrument`, `capture_stream` and `bringup` wait for the letter `G`.** The page's Start button sent it. All three ran to their end, with every checksum right.
* **Afterwards** every board got its own firmware back, and a comparison of the whole flash found no difference on the S3 and the C3.
* **On the C5,** the page wrote the image five more times while a program was reading flash all the time. That is when a C5 can [stop starting from flash](../bench/README.md#when-an-esp32-c5-stops-starting-from-flash). It started every time. Without the page's protection it never did, in five tries.
* **Resetting an ESP32-S3 twice in a row spoils its ADC.** The page used to do that by accident: Chrome on Linux and macOS lowers the two control lines one after the other, and that alone is a reset. The second reset then came while ESP-IDF's boot loader had the ADC [connected inside the chip](CAPTURE_TIMING.md). In 8 of 8 rounds the test signal spanned only 1,751 to 1,761 codes instead of 4,095. With one reset it was right in 8 of 8. The page now resets once, and `mcp_rpc` and `live_scope` also take the connection away when they start.
* **After esptool** Chrome could not connect, in 4 of 4 tries on the classic ESP32 and in the one try on the S3, until the port was reset or the board had left USB and come back. The backup script now resets the port, and the page says what to do.

Steps 4 to 6 of the guide also worked on the classic ESP32 with esptool: a backup in 12.5 minutes at 115200 baud, the example program, and the original firmware back.

**Not tested:** Chrome's own window for choosing a port. The test uses a stored permission instead.

## Historical S3 Direct-EDMA SDK Diagnostic, Case 00, Four-Board USB & Scaffolds

* **Historical Cell 11 (`7bce8f525541a72290fac9761ea81e76e66e4d6e763f8aaabfab4fcf8a4006e1`):** Preserved permanently (`D0..3` interior errors `2/2/1/1`, verified in [the 40 MHz regression](../tests/test_flagship_40mhz_regression.py)).
* **When a valid CLOSE is not enough (Case 00):** Earlier SDK USB export received `4,236,589` of `4,251,705` bytes (`15,116 B` missing mid-stream) despite a CRC-valid `CLOSE`; strict `EBM1` checks rejected it. Always verify via `host/ebm_stream.py`.
* **Four-board USB timing:** `0 / 37,748,736` changed flash bytes across `36 MiB`, `3,604/3,604` CRC32C replies; physical clock linkage: **ABSTAIN**.
* **Unmeasured scaffolds:** the CMake libraries for `esp32c6`, `esp32c5`, `esp32h2` and `esp32p4` (`L2` cross-build only), RP2350 blinded reference (`L2` host-vector checks only), and receive-only Observatory RX adapter.
