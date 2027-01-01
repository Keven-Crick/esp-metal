# SPDX-License-Identifier: MIT OR Apache-2.0
set(BARE "${CMAKE_CURRENT_LIST_DIR}/../../../baremetal")
idf_component_register(
  SRCS csi_streamer_main.c "${BARE}/dsp/rf_sense.c" "${BARE}/dsp/fft_q15.c" "${BARE}/dsp/pie_kernels_c99.c"
  INCLUDE_DIRS "${BARE}/dsp" "${BARE}/drivers"
  PRIV_REQUIRES esp_event esp_wifi nvs_flash)
# Types from <stdint.h> instead of the zero-SDK headers, and plain C also on the ESP32-S3. The results are the same bit for bit.
target_compile_definitions(${COMPONENT_LIB} PRIVATE EBM_HOST)
