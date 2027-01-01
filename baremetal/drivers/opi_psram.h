/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 8 MiB OPI PSRAM (APS6408L) 80 MHz DDR bring-up, DCache sync,
 * and mandatory MR8[2:0]=5 (32-byte hybrid burst) safe handoff.
 * Works identically in TARGET=ram and TARGET=flash (SRAM-resident). */
#ifndef EBM_OPI_PSRAM_H
#define EBM_OPI_PSRAM_H

#include "ebm_types.h"

#define EBM_OPI_BASE 0x3c800000u
#define EBM_OPI_LEN  0x00800000u

#define EBM_DCACHE_INVALIDATE 1u
#define EBM_DCACHE_WRITEBACK  2u

/* Map 8 MiB OPI PSRAM at 0x3C800000..0x3CFFFFFF @ 80 MHz DDR (32-byte DCache lines)
 * and verify 256 KiB PRBS writeback + invalidate + readback. Returns 1 on success. */
int ebm_opi_map_80mhz(u32 *out_init_mr4589);

/* Synchronize DCache lines over [addr, addr+len): cmd=1 invalidate, cmd=2 writeback. */
int ebm_opi_dcache_sync(u32 addr, u32 len, u32 cmd);

/* Unmap DCache cleanly, restore SPI0/DCache state, and restore APS6408L MR8[2:0]=5
 * (32-byte hybrid burst) with readback verification. Emits final_mr0123, final_mr4589,
 * and opi_handoff_ok. Returns 1 on success. */
int ebm_opi_safe_handoff(u32 *out_final_mr0123, u32 *out_final_mr4589);

#endif
