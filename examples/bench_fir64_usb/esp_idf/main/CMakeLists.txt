# SPDX-License-Identifier: MIT OR Apache-2.0
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." "../.." PRIV_REQUIRES esp_driver_usb_serial_jtag esp_hal_usb esp_hw_support esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
if(CONFIG_BENCH_OTG)
  target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler,--wrap=esp_restart_noos") # see way_back.h
endif()
