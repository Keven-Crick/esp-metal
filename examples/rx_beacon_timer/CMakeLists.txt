# SPDX-License-Identifier: MIT OR Apache-2.0
# Optional ESP-IDF RX-only companion, NOT zero-SDK. See README.md.
cmake_minimum_required(VERSION 3.16)
set(COMPONENTS main) # only main and its direct dependencies
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rx_beacon_timer)
