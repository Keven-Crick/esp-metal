# Provenance and exact evidence

Keven Crick. Independent Verification and Rediscovery + Extension. These are engineering observations, not a formal proof or a priority claim. [References](TRM_ZERO_SDK_ANCHORS.md), [Toolkit Guide](TOOLKIT_GUIDE.md), and [related implementations](STAGE0_FRONTIER.md) describe the register, pillar, and prior-art context.

## What zero SDK means

All 104 images (28 apps across `s3`, `c3`, `c5` and `esp32`, five of them also for the `c6` and two also for the `p4`) use only project C99 and assembly objects from [baremetal](../baremetal/README.md), plus the sample codec in `usb/src` for `accel_suite`, `capture_stream`, `live_scope` and `otg_stream`. No SDK, RTOS, libc, libgcc, linked ROM routines or binary libraries. ROM reset, download, initial clock state and CPU1 handoff are hardware dependencies. No claim about ROM internals. Native USB uses the ROM-selected PHY. Main RAM and flash paths share startup, vectors, apps and serial drivers. ESP32-C5, ESP32-C6 and ESP32-P4 have their own boot, serial and peripheral code in `baremetal/c5`, `baremetal/c6` and `baremetal/p4`. The other CMake C99 libraries are not linked into any image.

Reproduction: GNU Make, Python 3 and [Espressif GCC 14.4.0](https://github.com/espressif/crosstool-NG/releases/tag/esp-14.4.0_20261030) on `x86_64` or `aarch64` Linux. Archive SHA-256:

```text
affc6bad2249c80bf08d524af49d81bcc0fb49f0f47fccd6c7283af6d99a7e0a  xtensa-esp-elf-14.4.0_20261030-x86_64-linux-gnu.tar.xz
08ca85d4128795628317e264cb7771cb4191e04b2e374c84b196953e0b31986f  riscv32-esp-elf-14.4.0_20261030-x86_64-linux-gnu.tar.xz
9156e96aa34a6541c7806314fdc27e93e1d84712875638a6f1c1071586cc549b  xtensa-esp-elf-14.4.0_20261030-aarch64-linux-gnu.tar.xz
ecaa3a715190d0f45cd53771cc6e8ae9929976bc7a1ac307c8d5e11cac1ad014  riscv32-esp-elf-14.4.0_20261030-aarch64-linux-gnu.tar.xz
```

From `baremetal/`, `bash tools/matrix_all.sh` builds all 104 images twice in independent output directories (`312/312 cmp=0` across ELF, bin, and JSON; empty `nm -u`; object-only link traces; `0` `-lgcc`). The image packer looks for branches that leave the image and for calls through a register that can hold a ROM address, and stops the build if it finds one. It does not follow pointers stored in memory or returned by a function. The four core images for the classic ESP32 (`starter` and `instrument`) are still byte-identical to v0.1.0 RC6, on both `x86_64` and `aarch64` host toolchains. The S3 and C3 ones changed with the [start-up fix](BENCH_RESULTS.md#starting-after-a-real-power-up). Use **whole-file** SHA-256 hashes, not just the ROM checksum. See [current per-hash levels and memory footprints](BENCH_RESULTS.md#memory-by-image).

## Current image SHA-256 hashes

Only one of these images is in this repository: `s3_mcp_rpc_ram` is the program that the [oscilloscope in the browser](BROWSER_SCOPE.md) loads, in `web/scope_image.js`. Build the others and compare.

```text
1f54c4fab4d06b7b22729baa4798a9ffddf58581b3721a03f8df1f04421eb7cc  ebm_c3_accel_suite_flash.bin           [L4]
97c4c81a6dfa0a923d0aeeb50c3c17d22e5f7ea726b85eed40307e83382a7cd1  ebm_c3_accel_suite_ram.bin             [L3]
04e24fc2161b9bbddf55dcd71066f239f9f0ce9fbdbcd1ad7579d9b21c1bac2a  ebm_c3_audio_i2c_flash.bin             [L4]
0b820728fca44b732bed107beb80ffe56fa0c67f2333a9b8345e1ec3406f2ec0  ebm_c3_audio_i2c_ram.bin               [L3]
7f82c90508baf17e7589f0a423238f539dce522cb8acdea4155e6bc14499b41a  ebm_c3_dsp_rmt_flash.bin               [L4]
c10d5070d65b0409a81c73e3a7d4534927282e61b01ad000ac5b45ac1fc2ba28  ebm_c3_dsp_rmt_ram.bin                 [L3]
d97317813cc5deeaa129ff46c81850e3cefb6711f616a8edb3c5247769e8d2db  ebm_c3_instrument_flash.bin            [L4]
4a412b9e3679b064af357ce82f6befd7c0b9d0152ad9b78ac6cb60a4d2680436  ebm_c3_instrument_ram.bin              [L3]
d22f3e7b31ff03843d76245d16d0a58bc3945dc873807fd03d73e2c60026b2ea  ebm_c3_mcp_rpc_flash.bin               [L4]
819b9527019b796f8e61744bf01702baf873d85c63809d8282394d40a5c1a18d  ebm_c3_mcp_rpc_ram.bin                 [L3]
3205bbbb30e61c6bf79fb697093270eba167af63edda8a95f918aae5afc9ebd7  ebm_c3_rf_sense_flash.bin              [L4]
96e7a2d522fcc1da505326322198d1afabae25d2a432e65c392ebf6a009bc014  ebm_c3_rf_sense_ram.bin                [L3]
82a16cea481cc3287ce3a7dfe504013a930ce85156ae19e3a72344b21ce0d834  ebm_c3_rx_timing_flash.bin             [L4]
9aec6035c9d9bdfd07c7052c2039950ffc01ad1f1ca096bee461bff1d003dffe  ebm_c3_rx_timing_ram.bin               [L3]
71d4104cd917d3974d358e090a07526c2fa4a382b1fe1779d9fde2aed978ca39  ebm_c3_sci_instrument_flash.bin        [L4]
056df28203d57081b1d835efa8f5e3dd6e2e677b9092db91e7107724c5260bfc  ebm_c3_sci_instrument_ram.bin          [L3]
3561cef33b53d0c09deef6a9a89985a60aabec2dfd96918632e47eaf9685a424  ebm_c3_sdr_dsp_bench_flash.bin         [L4]
7b4842f22e3b8bfd20b85c31f4102cd8ef9d5cbaaca8f2657976def3be8d86b3  ebm_c3_sdr_dsp_bench_ram.bin           [L3]
d08b2090b245ccf274694c2c2feaa0b446cd7234dc8025767a81f321033ae586  ebm_c3_sec_bus_flash.bin               [L4]
297826dc9854c3c230e349e982faf08635660f414127b78704c82b01c0f6a774  ebm_c3_sec_bus_ram.bin                 [L3]
a36768934760f6c3dd027fe5a2a2d9e0f558593425481eb38594433e15ebd7db  ebm_c3_starter_flash.bin               [L4]
af842cbbc80b9397238787402f2a8b82883bbc418a30e4614cba4733950c1377  ebm_c3_starter_ram.bin                 [L3]
d3c58d623973bc83cf11185b03627ef6ae8f9326842f77304ad56a19d346c6d2  ebm_c3_toolkit_stress_flash.bin        [L4]
a1b58c5dd7f81a2804de207c6204fd1e5b4be3cae5a8acf41fd54c3da43e0d7b  ebm_c3_toolkit_stress_ram.bin          [L3]
0ccd0ac13f5e630d5d5069a265f2c0b82048b8d7a06f816ede8f6f5156fd7b2f  ebm_c5_bringup_flash.bin               [L4]
9fa833c7f31c9a7d8be131ab17f73b198ea25bf241ca43d47006b82ef0d0d681  ebm_c5_bringup_ram.bin                 [L3]
fd7e3ef2517f975bcaf6a7169c4705e8e47f987a389e1f960569d992bad0d2eb  ebm_c5_c5_iq_probe_ram.bin             [L3]
1a20c3af6d4e4cc3057b40dea1d1c4c2478dba4d1020930b89d46e84e98f11f4  ebm_c5_live_sdr_ram.bin                [L3]
cf380d5b5f1565676bd906691a195d17ebf87cade5cfddaa576d60c9d3204dc3  ebm_c5_rf_rx_ram.bin                   [L3]
9e3089a5cb46c2dec454197859b6be0436a4803eb0616b81cc95730cc3e66f0c  ebm_c5_rf_sense_flash.bin              [L4]
643441992db7c3c9b37108177eb3e4d1cd660d173a9fa9423d668140f8d9991f  ebm_c5_rf_sense_ram.bin                [L3]
9c052754338f50f77e97a6ee5b962c1576b1818e2452f3f8c3381b4985a2794f  ebm_c5_rx_timing_flash.bin             [L4]
a1ca631a0945789950aee5e79e4a1b92c67bf2c4a777c33b4de157209ff2a9ed  ebm_c5_rx_timing_ram.bin               [L3]
992ca1d48682fafa9690eedeeb788bc4cb91becdbe7bec88179e5d96bd85915f  ebm_c5_sdr_dsp_bench_flash.bin         [L4]
5c6f68d6b96dd95d5b8240d548da7d6dbb1cdf52f3495fffd5e1b1123d047ce4  ebm_c5_sdr_dsp_bench_ram.bin           [L3]
ab4d131f88ad2e7ce1551b543950e32a2e32442e67b94166fceccd3d0f8992ab  ebm_c6_mcp_rpc_flash.bin               [L2]
047612829d32682f5119a9889fbed98aa19dbbd0ca86b855c41e29e299b623d0  ebm_c6_mcp_rpc_ram.bin                 [L2]
f9f3e2ddb68dc0a174a90f5283c90b42beb336d8d1137c89b49dccb00896b8dc  ebm_c6_rf_sense_flash.bin              [L2]
bafa7de973d33a6092de2441d819c7047347ef7a1b8a84f67931c650b3448d44  ebm_c6_rf_sense_ram.bin                [L2]
27610096862382625af5b652da8dbef2f236b41a66e40815ca56800b8942f1f5  ebm_c6_rx_timing_flash.bin             [L2]
bd519ef5ed0af32eca4bdd6d704ce008a04430a4228fe8f0a13f7154578f40d7  ebm_c6_rx_timing_ram.bin               [L2]
54e6f74b18afad759b08cf6b13c788f0a6021af0c78bad13508e1200df85b40e  ebm_c6_sdr_dsp_bench_flash.bin         [L2]
e8499174ab79e4ec257f5e5e370a71f29ee156e40fea5ca54bcae1a3cd501a73  ebm_c6_sdr_dsp_bench_ram.bin           [L2]
021011414480c4ad6ec98396a01535eae85d56558f3bce5d8ba56b2ab76f9be9  ebm_c6_starter_flash.bin               [L2]
eb27445b1b48141ecbd92d91175a07af3cd1dc01d20e6722052e6f3d4373b050  ebm_c6_starter_ram.bin                 [L3]
52c6d8d4e392cb9ac3497505853919f17880e4f1bf6ff8943230999fa53e24ca  ebm_esp32_accel_suite_flash.bin        [L4]
001c7d49764be7f108babc08192d5e25f16cbbcfb4b865d563a91bc879958703  ebm_esp32_accel_suite_ram.bin          [L3]
9261ff3ac28dfe65a5bc1132d6588573f3318a49b7fb676c9d33f9793607c069  ebm_esp32_dac_audio_flash.bin          [L4]
e7e2a85b770ea00a2baa6ce8338042f744707d61d235b0da28f85130056fafed  ebm_esp32_dac_audio_ram.bin            [L3]
cad8555084e4efaa9dfcdc096ad354316d19b239617fc67b5f490037d305d275  ebm_esp32_instrument_flash.bin         [L4]
24eb9a34d337bc0db496dc06785d47430cbe8e880aa9d6d65032cd477429f459  ebm_esp32_instrument_ram.bin           [L3]
7f07babd88b6dc000fb4c72736c54eb9765ba0ffe836ed004781cd68096da9e6  ebm_esp32_mcp_rpc_flash.bin            [L4]
288ab4a01a3d2db236e25b85709e14550181d3594621e3776600dd2e92fc157d  ebm_esp32_mcp_rpc_ram.bin              [L3]
b485e5308a3ce8df4537cee446a12697815fe663f93bbefda126b4004ef7760b  ebm_esp32_rf_sense_flash.bin           [L4]
401e156acb6e0e7d564ad113664c404d68665986f024ba5e4d8db58278507b85  ebm_esp32_rf_sense_ram.bin             [L3]
f71d1e684b60f198e1a77583dff1a049115ef4f0518bde08b2525c969429e14c  ebm_esp32_split_bank_bench_flash.bin   [L4]
3c6546ba9572a4994615e21cc2d1ad3ae186c282d9dc736aadfdecb06de8a342  ebm_esp32_split_bank_bench_ram.bin     [L3]
050c4974bc34182c4703d1a0f813d3972b3e7ca8f0d8b367b869d857c6374896  ebm_esp32_split_bank_flash.bin         [L4]
c056c9cb9395c3f592c20cf4e2b22d5e8833aea410f8001842ca5113d5dadafd  ebm_esp32_split_bank_ram.bin           [L3]
7e45ca51a92d123487c0d97d75c1649beac65aa7024ec6f435f88039487c0658  ebm_esp32_starter_flash.bin            [L4]
5d9026cfd1ff3cb272e439d86b1c8b1ab86714371851afa8cc71f6cdf4fe552d  ebm_esp32_starter_ram.bin              [L3]
5610886e8e5d69babffd359285f1c7a62158bd8b85da36b0f975e4979b0bf105  ebm_p4_mcp_rpc_flash.bin               [L2]
8cece84c6511034dbf6d0a539d10465189af36cd14277accf767bf5ee0b3b566  ebm_p4_mcp_rpc_ram.bin                 [L2]
f1f8820dfe9897c8fd78d06051d78fdefe22a4215061c7645e3f07e599f62555  ebm_p4_starter_flash.bin               [L2]
aa02486b15b781c12eb3331f473f8dab18325a4da00be1f5cbf079a45bf08b9e  ebm_p4_starter_ram.bin                 [L2]
d7bcf11ff34173c65b47fa89ae446b46f57f34c53f6362dff9b6f46aa712eeae  ebm_s3_accel_suite_flash.bin           [L4]
cb3860450eaf748ca98a5559c221c895e534180b012fa72dcb604de636814e21  ebm_s3_accel_suite_ram.bin             [L3]
aae812ce624ce61cf406ca1c77e6809609b5379d86094db5f631130a4964be9d  ebm_s3_capture_stream_flash.bin        [L4]
1959540ec1a5a73472d481bd8c391bb74a2325596ba280fce64d602eb43f9c4b  ebm_s3_capture_stream_ram.bin          [L3]
9d483bcbd62325e984dfd6e96a7c2a6d61b5e80629db767df8df77c16d19fdfa  ebm_s3_dsp_rmt_flash.bin               [L4]
5b5e2103c2a4da826dd4af0f4a7094c2d7ed441991c66911d05e0b752792eace  ebm_s3_dsp_rmt_ram.bin                 [L3]
560f0cfad953c6b351931273a12a53e82cd7f1682a8a58a060e4ccec9fe48943  ebm_s3_edma40_zero_discard_flash.bin   [L4]
80c952366ce8f3648ac1767c25f78f24dbdb96f08dda4ec780ed7dc689710d46  ebm_s3_edma40_zero_discard_ram.bin     [L3]
dc88a13e6289d0e0b2662b0f0ff341a728b4e650ebb1c0f45df38438d70ec74f  ebm_s3_gfx_amoled18_flash.bin          [L2]
3fb1761b584de89e5bb5245eee0a58de0a09cae5eeb082a779ac5af3e27fc28f  ebm_s3_gfx_amoled18_ram.bin            [L2]
328204af4b8dc7e0b7a5a9bafe9a441503f74269590c3f314c4f0dd2383d1462  ebm_s3_gfx_bench_flash.bin             [L4]
9a5dcf3670f5267c85230a0b87e186e79ec5710e9ebba1ca65658ca9ec87b80a  ebm_s3_gfx_bench_ram.bin               [L3]
b14fe64698ff1edb2361ea64885b4848c0681bbf39f5a1ce57ce4ae414707053  ebm_s3_heltec_park_flash.bin           [L4]
b14fe64698ff1edb2361ea64885b4848c0681bbf39f5a1ce57ce4ae414707053  ebm_s3_heltec_park_ram.bin             [L3]
6a2b7ff76aa124e167955285df4228b146b99d1c15046beac2653c6823ed8962  ebm_s3_instrument_flash.bin            [L4]
7cb4891932dd7270c18074a9164d995e1f7971bc23ea8f4935950172673440b1  ebm_s3_instrument_ram.bin              [L3]
347a091f58f0c1cfa0c33abaaa9a16c047bf60522077a311901e26c36679c29a  ebm_s3_live_scope_flash.bin            [L4]
3f0e573e776026973b02fdb41a65e8a0f6292ed400f231a8e05cd5648bd38741  ebm_s3_live_scope_ram.bin              [L3]
a05a64159d03d84adbf9c6deae20dd3b539f692c4c478112f849fd3dca944356  ebm_s3_mcp_rpc_flash.bin               [L4]
df711c2385c1032b51d7667ee1d7c36fa9858d1e42c6b9a0b23ef0db3c3d4061  ebm_s3_mcp_rpc_ram.bin                 [L3]
b9f6e0bf7fad96fa39058f1191553ef032e8ab76c714dfadcddf8a81b8cd6e3d  ebm_s3_otg_stream_ram.bin              [L3]
3a8153956fc96002a1c45aefbb1bbf8c4d0ec8f5296fa425524883343b3cce6d  ebm_s3_pie_dsp_bench_flash.bin         [L4]
96cce7c53b98fcfcc9e4d978df5e00a53fb1c0c7eb024447903f165c7215ef56  ebm_s3_pie_dsp_bench_ram.bin           [L3]
530d113384cbe4fd09525587c5747506f96870481bf4c1e4c71a326d6ae9f2f2  ebm_s3_rf_sense_flash.bin              [L4]
05c93e2a7dd28058fe7ed27bd6076f5c1c1658b2e89bcc1b2393197f3d55ba71  ebm_s3_rf_sense_ram.bin                [L3]
40cd1702218f9efd981e613c1e1fe8496a7c8542bd5cefdc3138913d8646ebde  ebm_s3_rx_timing_flash.bin             [L4]
15ab67cd1952ac63adf148972b70a4984b2f570a945f04af790bebfafa2c417d  ebm_s3_rx_timing_ram.bin               [L3]
8691289a9a5a3819b66416d0b0724066ef2b600f4557288023aa956d9261332f  ebm_s3_sci_instrument_flash.bin        [L4]
9cf4856487e1f13807eafa6ec5783df4f2f9108091b38617d99c0a61756d8da6  ebm_s3_sci_instrument_ram.bin          [L3]
01e8a0620093fe531d5567c720d22ae616de8d6b31c3155ef882ed263f9fb4da  ebm_s3_sdr_dsp_bench_flash.bin         [L4]
3f8e32176ff0c599053ff431f26f72670abdc98b4ce075e9ef177f5d14275233  ebm_s3_sdr_dsp_bench_ram.bin           [L3]
ddb72b3f9934aef12a99e46353ed2ffce9a706276bd1c48e353d4808dc54a454  ebm_s3_sec_bus_flash.bin               [L4]
d49f47e531920b23e4f5fe69a7a5fc7d907c4b5f3dbcbf34ffb8ed8bf3a7208b  ebm_s3_sec_bus_ram.bin                 [L3]
7f32e5728c60668eb44789b46f2266486bc5399aeb9b2f7e28f79d2c524494a8  ebm_s3_starter_flash.bin               [L5]
2612c843f79342140d5cce98253bc59dcc9446349da003063d0b568c67878a2a  ebm_s3_starter_ram.bin                 [L3]
8e6abd0a094a271c0f1648db2658fb1ffff0b5c36831b705281bc78d9eebfc96  ebm_s3_sx1262_rx_flash.bin             [L4]
11f0dacdc4d8e7f20c3e25e8e4960c51454d2317bfb708ef68dada895253b098  ebm_s3_sx1262_rx_ram.bin               [L3]
5b6ae80078ebba3b13607c97fc69b68ed3d98c71c727663dc6376e271c39dbdc  ebm_s3_toolkit_stress_flash.bin        [L4]
769daf4c8e3c21229f0670fc8f3ad13a1a83dbdb553b284b6ddbb4e329ba41ea  ebm_s3_toolkit_stress_ram.bin          [L3]
```

## What ran on a board

Every image above with `L3` or higher ran on a real board as exactly this file: RAM images once, flash images after at least two separate hard resets. `L5` means on two boards.

| Images | Board |
|---|---|
| `s3_*`, except the next two rows | Seeed XIAO ESP32-S3. `starter` ran on two of them |
| `s3_sx1262_rx`, `s3_heltec_park` | Heltec WiFi LoRa 32 V4.3 (ESP32-S3R2 version). [What was checked for the park image](RF_EVIDENCE.md#transmit-protection) |
| `s3_gfx_amoled18` | **Not run as this file.** The build before ran on a Waveshare ESP32-S3-Touch-AMOLED-1.8: `8abd5554...` from RAM, `55f8af14...` from flash |
| `c3_*` | An ESP32-C3 board |
| `esp32_starter`, `esp32_instrument` | AITRIP ESP-WROOM-32 |
| `esp32_dac_audio`, `esp32_mcp_rpc`, `esp32_accel_suite`, `esp32_split_bank`, `esp32_split_bank_bench`, `esp32_rf_sense` | Another classic ESP32 board (ESP32-D0WD-V3, revision 3.1) |
| `c5_*` | Seeed XIAO ESP32-C5 |
| `c6_starter` from RAM | Seeed XIAO ESP32-C6 |
| All other `c6_*`, `p4_*` | **None.** They are only built |

Afterwards every board got its own firmware back. A comparison byte for byte or the chip's own checksum of the whole flash confirmed it. The Heltec keeps `heltec_park` in flash, because its own firmware [transmits as soon as it starts](RF_EVIDENCE.md#transmit-protection).

## Where the newer register maps came from

* **Accelerators:** Espressif's technical reference manuals for ESP32 (v5.9), ESP32-S3 (v1.8) and ESP32-C3 (v1.4). The Montgomery multiplication follows Koc, Acar and Kaliski (1996).
* **SX1262:** Semtech data sheet DS.SX1261-2.W.APP, revision 1.2. The pins follow Heltec's V4.3 schematic and were checked against Meshtastic's `variant.h` for the same board. The quad PSRAM sequence follows the ESP32-S3 manual and AP Memory's APS1604M command set.
* **Core voltage of ESP32-S3 and ESP32-C3 (`core/voltage.c`):** written after ESP-IDF v5.5.6, so under Apache-2.0 only. The file names its sources. ESP-IDF's public code for a transfer on the chip's internal bus is for the ESP32-S2. That S3 and C3 use the same addresses and select bits was checked in Espressif's published ROM files.
* **ADC start value of ESP32-S3 and ESP32-C3 (`core/adc.c`):** also written after ESP-IDF v5.5.6, under Apache-2.0 only, with its sources named. It gave the same value as ESP-IDF's formula for 3 million random eFuse contents. The same file takes away the connection inside the ADC that ESP-IDF's boot loader can leave behind.
* **Millivolts from the ADC (`drivers/ebm_adc.c`):** also written after ESP-IDF v5.5.6, under Apache-2.0 only, with its sources named. On a PC, it was compared with ESP-IDF's own code: 7 million readings for each of the three chips, with 3,000 random sets of factory data. The results are at most 4 mV apart on the ESP32-S3, 3 mV on the ESP32-C3 and 1 mV on the classic ESP32. There is one exception: for some factory data, a product in ESP-IDF's code gets too large for 64 bits near the upper end of the S3's widest range. There, the driver follows the exact formula.
* **Clearing the sample counter of the ESP32-C3's ADC (`apps/mcp_rpc_main.c`, `drivers/ebm_adc.c`):** ESP-IDF v5.5.6 shows how, in `adc_ll_digi_dma_clr_eof()`. The loop here is our own.
* **PWM (`drivers/ebm_pwm.c`):** the technical reference manuals. That the classic ESP32 must not get a second change while it is still busy with the first is from ESP-IDF v5.5.6, `ledc_ll_set_duty_start()`. The loop here is our own.
* **SPI, second serial port, interrupts and timing (`ebm_spi.c`, `ebm_uart.c`, `ebm_irq.c` and `ebm_probe.h` in `drivers`):** the technical reference manuals, and for the classic ESP32 also Espressif's [list of its errors](https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/index.html). Two facts about the serial port are from ESP-IDF. On S3 and C3, a reset inside the port has to come before that of the whole port, or it sends a wrong byte (`uart_ll_reset_register()`). And the pause after the last byte has to be set to 0. The code is our own.
* **Software radio and motion sensing (`dsp/sdr_decim.c`, `dsp/harmonic_sdr.c`, `dsp/rf_sense.c`):** our own code, arithmetic only. It touches no peripherals. The ADC steps in `apps/rf_sense_main.c` are those of `apps/mcp_rpc_main.c`.
* **The program inside the web page (`web/scope_image.js`):** it contains `core/voltage.c` and `core/adc.c`, so it is under Apache-2.0 only.
* **ESP32-C5:** the ESP32-C5 technical reference manual, ESP-IDF v5.5.6 and Seeed's schematic for the XIAO ESP32-C5, revision 1.1. `c5/analog_bus.c`, `c5/boot.c` and `c5/periph.c` follow ESP-IDF's public C source in some steps, so they are under Apache-2.0 only. Each names the files it follows.
* **Radio of the ESP32-C5 (`c5/rf_rx.c`):** Espressif does not document it. The register sequence was worked out from Espressif's public headers and by analysing `components/esp_phy/lib/esp32c5/libphy.a` of ESP-IDF v5.5.6, which is [esp-phy-lib](https://github.com/espressif/esp-phy-lib) at commit `5695f4f3`. Its SHA-256 is `dbf33c418c8d408d4005c849d12a1432deea82e2e5e57de3c8ddf914d104fffb`. Espressif offers it under Apache-2.0, in object form. One table with 15 entries is the same as in the library, and two routines take the same steps as its own. The library itself is not in this repository, not linked and not needed. All files that drive this radio are under Apache-2.0 only. [Which parts are public and which are not](C5_RADIO.md#where-the-driver-comes-from).
* **Radios of the ESP32-S3 and ESP32-C6 (`radio/s3_radio_backend.c`, `radio/c6_radio_backend.c`, and the files they share with each other):** written from a hardware specification. Its authors studied published documentation, permissively licensed projects, GPL-licensed projects (for facts only) and Espressif's Apache-2.0 [esp-phy-lib](https://github.com/espressif/esp-phy-lib) at commit `cecd9b9`. Register values of the analog front end derive from that library. The author of the driver did not read the GPL-licensed sources. Measurements by simantic-dev (`esp-open-radio`, MIT) and h0m3us3r (`eSpDR`, 0BSD) were used for the PLL and the order of the receive chain. Raw sample capture on ESP32 chips was first published by ESPARGOS, and reception through mixer harmonics on the ESP32-C6 by Konrad Beckmann. The files with values from the library are under Apache-2.0 only. This is not a clean-room implementation. [More about it](RADIO.md#where-the-driver-comes-from).
* **The same interface for the ESP32-C5 (`radio/c5_radio_backend.c`):** a layer over `c5/rf_rx.c`, with the streams of `apps/live_sdr_c5_main.c`.
* **Decoders for what the radios record (`bench/radio_samples.py`, `bench/lte_mib.py`):** the Bluetooth Core Specification, IEEE 802.11, and 3GPP TS 36.211, 36.212 and 36.331.
* **Comparing clocks (`radio/rx_timing.c`, `apps/rx_timing_main.c`):** the technical reference manuals and ESP-IDF's public headers, [register by register](RX_MAC_TIMESTAMPING_RESEARCH.md). It uses no radio.
* **ESP32-C6:** the ESP32-C6 technical reference manual and ESP-IDF v5.5.6. `c6/boot.c`, `c6/periph.c`, `c6/mcp_rpc_main.c` and `c6/ebm_c6.h` are under Apache-2.0 only, for the same reason.
* **ESP32-P4:** the ESP32-P4 technical reference manual and ESP-IDF's public headers and C source. Each file in `baremetal/p4` names what it follows. All are under Apache-2.0 only, for the same reason, except `starter_main.c`, `link_ram.ld` and `link_flash.ld`.
* **USB-OTG of the ESP32-S3 (`drivers/dwc2_otg_s3.c`):** the ESP32-S3 manual (v1.8) for the FIFO rules, the DMA modes, the transceiver, resets and the watchdog. It leaves out the registers of the USB controller itself, so their addresses and bits come from Espressif's register headers and SVD file. How endpoint 0 behaves with DMA is described in the comments of TinyUSB (MIT) and Zephyr (Apache-2.0). The code is our own.

## Archival standalone predecessor hashes (superseded by the receipts above)

Earlier standalone development binaries (pre-unification shared drivers) were previously verified on physical silicon under these archival hashes; their replacements above ran on real boards too, `gfx_amoled18` in the build before the current one:

```text
ca7b0593a089cf0fa1f4633d509c9fa588f21140b93548eba5c1dddab2b30211  ebm_s3_gfx_amoled18_flash.bin (standalone L4)
2329e1c77aad5e76892ce06e1b7a938b0f4d092baa25cdd6668eb6d6fef0aaa9  ebm_s3_gfx_amoled18_ram.bin (standalone L3)
d7159b77e434888a094a9f670d7a26d7dcbb1ac445f13ecc90f48b00a72ffd7d  ebm_esp32_dac_audio_flash.bin (standalone L4)
1d5c29fdcfb227621f90eb3b41c486a0c8676f011c403fd2a8f9d4f218511ad4  ebm_esp32_dac_audio_ram.bin (standalone L3)
82cdc5a150e7157b2050dc28619650821bffae92009108d81d180b8b906fdf79  ebm_s3_toolkit_stress_flash.bin (standalone L4)
00d84e01ea91d40f11e7945f9465ed8bd2b01e626bf5b6317c10d2f8b2e1b82e  ebm_s3_toolkit_stress_ram.bin (standalone L3)
c605425a95c5ce37a58d4517f3d4521966723b2872e8d028bd18cd90c1cb3877  ebm_c3_toolkit_stress_flash.bin (standalone L4)
b51ce882d4c72b796fbffc06d431be5361b17eebb9cdfc1b36d0a05bfcc5abcb  ebm_c3_toolkit_stress_ram.bin (standalone L3)
fdbecfabfdd58b6f6cd86c3f670a9d9546e8ab2590b1a411ccb05df02b71ffbc  ebm_s3_sci_instrument_flash.bin (standalone L4)
f76cefdfc7a97faec569d219e7c2ad6c82c9e2b8a9815b65efd8e2b22835eade  ebm_s3_sci_instrument_ram.bin (standalone L3)
dacffc3c94b4e9465901c4238b2d8ec7f1779bfcabd84ff567cb9ef07cba26a2  ebm_s3_edma_ab_ram.bin (standalone L3)
e23ef6e9697ab8b81d4ed755eb16cdcd867f8e44af7901819b907b270a4c5162  ebm_s3_gfx_bench_flash.bin (standalone L4)
fc65c7a5f7b9fefc49dd1ddd1e864aa0894f19a0195fc8a75b0a799c0135c5f1  ebm_s3_gfx_bench_ram.bin (standalone L3)
5a8aaf4bb9d251715537fd2f4e9c16320d96112048ac9e5666784e6d34b2fb88  ebm_c3_audio_i2c_flash.bin (standalone L4)
810fa482a5cff6bbdb8dbee17eebf0a7d36677d7c41b93bbb3fb0d47182c2db8  ebm_c3_audio_i2c_ram.bin (standalone L3)
4ee878f7dbf8e85d42f62379d503d27d060f32482ee04e15031e58f40adc231d  ebm_s3_dsp_rmt_flash.bin (standalone L4)
8c389f357b9eaa6340b3e82776ad7ad265a1be739c1a7bf232f83f05a4bdf5bb  ebm_s3_dsp_rmt_ram.bin (standalone L3)
77eefa276e09f2b6c8b98998458b7b922592416e6c935e3108249b49982293ea  ebm_c3_rmt_flash.bin (standalone L4)
3a4a82f79b0f008c1d2962b1434030bf021fbb49c678c4432f5957d6fc37409e  ebm_c3_rmt_ram.bin (standalone L3)
a5b4af80658d41969358b04f8b727c106dc1e1ae0e768321ade42a66d0e03b12  ebm_s3_sec_bus_flash.bin (standalone L4)
039972768b12fb7da493dccb920d3312d0712ada50e76cb408473ac652346ae6  ebm_s3_sec_bus_ram.bin (standalone L3)
1f00261702c321cc72465f0cefec5fd94f7c9f8f8293ac56b5df5d4827778cf0  ebm_c3_sec_bus_flash.bin (standalone L4)
1aa4ffacfd16599ccad120a7a1fb6564717a9e94535b11b2723d8eeaf831fb82  ebm_c3_sec_bus_ram.bin (standalone L3)
```

Pre-fix classic ESP32 `mcp_rpc` builds (`9fd75150059f29a4187fa1709762831b3231486dc1c5ecd298d6f69102ed75a4` RAM, `4124252c17b069d7631877ff9ea3568ae3e228043a6224364f36ab08bc1c6cc3` flash) were first-contact probed on classic ESP32 silicon, where four classic ESP32 register quirks were diagnosed and fixed to produce promoted L3/L4 `dfd5c09e...` and `97f18f76...`. The current images listed above have since replaced both. Prior classic ESP32 instruments (`aae73961...` L4, `05d9d25c...` L3) and pre-handoff S3 instrument (`efc8f3f8...` + repair `dc5c8324...`) remain cited strictly by exact hash.

## Archived measurements, not release downloads

Historical single-core RAM probes and SDK bench files (SHA-256). Not distributed; example rebuilds are not assumed byte-identical:

```text
7a8dd810ac2b2154a85c1f955fc22d9385d6e56c4d63db426970d65ea244637b  ebm_c3_bench.bin
4b186ce85773e6619b4f11faf7660509ae6f32f9ba9f008b01ad3f2b96eb4054  ebm_c3_zerosdk_ram.bin
a969b9f0c807eb627a249fb91f4c6056b65983d45847649df3efafd3077e9e46  ebm_lx6_bench.bin
939acf1e4e7cb0a39f7e4b030b92d414774ede18945d47be1cc22691f66f810f  ebm_lx6_leapfrog.bin
4f4e8c1b04222bfc389b29f5310322e67dbff6eb05211d6d26c28f6b4e7d5c73  ebm_lx6_zerosdk_ram.bin
e541f34c492fe471d47cc74d68a236c727d7f560a5af2db19822af698d644258  ebm_s3_bench.bin
0cf54df68ff4187b02695f091b55861824f7f15f275cb3dee3b708aa49a5544d  ebm_s3_leapfrog.bin
ab2bf90abc8d55fe399e29fc7e5857db1c5b67d962f4ed2f1a813c67a3bd03e7  ebm_s3_zerosdk_ram.bin
```

Original historical 40 MHz B64 SDK Cell 11: `edma_matrix/matrix01/11.ebm`, SHA-256 `7bce8f525541a72290fac9761ea81e76e66e4d6e763f8aaabfab4fcf8a4006e1` (synthetically tested in [the waveform regression](../tests/test_flagship_40mhz_regression.py)). The [RP2350 generator](EXTERNAL_BENCH_WIRING.md) uses Raspberry Pi [2.2.0](https://github.com/raspberrypi/pico-sdk/tree/2.2.0/src) definitions as references; host vectors only.
