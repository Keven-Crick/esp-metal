/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#ifndef ESP_METAL_WHOAMI_H
#define ESP_METAL_WHOAMI_H
#include <stddef.h>
#include "ebm_common.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Disjoint buffers. Output is NUL terminated, empty on error if space permits. */
ebm_status_t ebm_whoami_json(const ebm_whoami_t *board, char *out, size_t capacity);
#ifdef __cplusplus
}
#endif
#endif
