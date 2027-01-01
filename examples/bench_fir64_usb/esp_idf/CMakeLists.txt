# SPDX-License-Identifier: MIT OR Apache-2.0
# The benchmark with ESP-IDF and esp-dsp. Not zero-SDK. README.md one folder up says which version, and how to build and run it.
cmake_minimum_required(VERSION 3.22)
set(COMPONENTS main) # and what it needs, instead of all of ESP-IDF
# Settings and lock file stay in the build folder, so that both variants can exist side by side.
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
set(SDKCONFIG_DEFAULTS "${CMAKE_SOURCE_DIR}/sdkconfig.defaults")
if(BENCH_OTG)
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_SOURCE_DIR}/sdkconfig.otg")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_BINARY_DIR}/dependencies.lock")
idf_build_set_property(COMPILE_DEFINITIONS "CFG_TUD_VENDOR_RX_EPSIZE=64" APPEND) # TinyUSB: letters from the PC are short
set(PROJECT_VER "1") # otherwise ESP-IDF writes the output of "git describe" into the image, and every commit would give another one
project(fir64_idf)
