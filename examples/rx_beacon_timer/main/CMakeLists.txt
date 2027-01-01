# SPDX-License-Identifier: MIT OR Apache-2.0
set(BARE "${CMAKE_CURRENT_LIST_DIR}/../../../baremetal")
idf_component_register(
  SRCS rx_beacon_timer_main.c "${BARE}/radio/rx_timing.c"
  INCLUDE_DIRS "${BARE}/radio" "${BARE}/drivers"
  PRIV_REQUIRES esp_event esp_wifi esp_timer nvs_flash soc)
# Use <stdint.h> types from drivers/ebm_types.h; hardware SYSTIMER is read directly via soc/systimer_reg.h.
target_compile_definitions(${COMPONENT_LIB} PRIVATE EBM_HOST)
