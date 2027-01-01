# SPDX-License-Identifier: MIT OR Apache-2.0
# Optional ESP-IDF example, not zero-SDK. See README.md.
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main) # and what it needs, instead of all of ESP-IDF
# The settings stay in the build folder, one set per chip. New ones start with channel estimates (CSI) switched on.
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
file(WRITE "${CMAKE_BINARY_DIR}/csi_streamer.defaults" "CONFIG_ESP_WIFI_CSI_ENABLED=y\n")
set(SDKCONFIG_DEFAULTS "${CMAKE_BINARY_DIR}/csi_streamer.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(csi_streamer)
