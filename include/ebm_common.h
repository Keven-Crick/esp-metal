/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#ifndef EBM_COMMON_H
#define EBM_COMMON_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef enum { EBM_OK=0, EBM_INVALID=-1, EBM_IO=-2, EBM_NO_SPACE=-3 } ebm_status_t;
/* Do not reorder: the numbers are part of the interface. */
typedef enum { EBM_C6, EBM_S3, EBM_C5, EBM_H2, EBM_LX6, EBM_C3, EBM_P4 } ebm_chip_t;
enum { EBM_DMA_LOOPBACK=1, EBM_RX=2, EBM_TX=4 };
typedef struct { uint32_t silicon_verified, experimental; } ebm_capabilities_t;
typedef struct {
    uint32_t schema_version;
    ebm_chip_t chip;
    char rev[16];
    uint32_t flash_bytes, psram_bytes;
    ebm_capabilities_t capabilities;
    uint8_t rx_only_bridge_compatible;
    uint32_t max_dma_mhz;
    char usb_mode[16], firmware_id[32], sdk_version[32];
} ebm_whoami_t;
#ifdef __cplusplus
}
#endif
#endif
