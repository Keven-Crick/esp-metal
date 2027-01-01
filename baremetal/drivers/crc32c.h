/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* CRC-32C (polynomial 0x82f63b78, reflected) four bytes at a time from 4 KiB of tables. */
#ifndef EBM_CRC32C_H
#define EBM_CRC32C_H

#include "ebm_types.h"

/* Build the tables. Call once before ebm_crc32c. */
void ebm_crc32c_init(void);

/* Same contract as ebm_crc32c_update: start with 0xffffffff, invert the last result. */
u32 ebm_crc32c(u32 crc, const u8 *p, u32 n);

#endif
