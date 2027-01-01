/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK ESP32-S3R2 2 MiB Quad SPI PSRAM (AP Memory, CS1=GPIO26) driver.
 * Leaves GPIO33..37 completely untouched (free GPIOs on S3R2, incl. Heltec V4.3 Vext/LED/ADC). */
#ifndef EBM_QUAD_PSRAM_H
#define EBM_QUAD_PSRAM_H

#include "ebm_types.h"

#define EBM_QPSRAM_BASE   0x3c800000u
#define EBM_QPSRAM_BYTES  0x00200000u /* 2 MiB = 32 x 64 KiB MMU pages */

typedef struct {
    u32 id_word0;        /* Little-endian bytes [0..3]: [7:0]=MFID(0x0D), [15:8]=KGD(0x5D), [23:16]=EID[47:40] */
    u32 id_word1;        /* Little-endian bytes [4..7]: EID[31:0] */
    u32 detected_bytes;  /* 2,097,152 for 16 Mbit S3R2 */
    u32 spi1_probe_val;  /* Expected 0x5A6B7C8D via SPI1 0x02/0x03 */
    u32 prbs_seed;
    u32 prbs_crc32c;
    u32 bad_words;
    u32 write_cyc;
    u32 read_cyc;
    u8  id_ok;
    u8  spi1_probe_ok;
    u8  map_ok;
    u8  neg_mut_caught;  /* 1-word mutation fail-closed negative control */
    u8  handoff_ok;      /* Clean Exit QPI (0xF5) + DCache/SPI0 restore */
    u8  all_ok;
    u16 fail_stage;
} ebm_quad_psram_res_t;

/* Pure C99 ID decoder (host-verifiable). */
u32 ebm_quad_psram_decode_size(u32 id_word0);

/* Execute full 2 MiB Quad PSRAM bring-up, PRBS CRC-32C check, negative control & clean handoff. */
int ebm_quad_psram_test(ebm_quad_psram_res_t *res);

#endif
