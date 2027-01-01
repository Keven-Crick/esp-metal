/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Second code bank for the classic ESP32, so that two cores can run at full speed.
 *
 * The SRAM consists of 32 KiB banks, and each bank serves one access at a time (ESP32 TRM 3.3.5.3).
 * All code normally runs from SRAM1, where two busy cores keep waiting for each other. A function
 * marked EBM_SRAM0 runs from SRAM0, which has banks of its own. To run one job on both cores, give
 * core 1 its own copy:
 *
 *     static u32 filter(u32 first, u32 last) { ... }
 *     EBM_SRAM0 static u32 filter_core1(u32 first, u32 last) { return filter(first, last); }
 *
 * The boot ROM loads SRAM0 together with the rest of the image. A marked function takes along the
 * functions it calls in the same file. Calls into other files still run from SRAM1; the build lists
 * them. Constants and variables stay in data RAM. On other chips the macro does nothing. */
#ifndef EBM_SPLIT_BANK_H
#define EBM_SPLIT_BANK_H

#ifdef LX6
#define EBM_SRAM0 __attribute__((section(".sram0"), noinline, noclone, flatten))
#else
#define EBM_SRAM0
#endif

#endif
