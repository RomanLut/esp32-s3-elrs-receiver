cmake_minimum_required(VERSION 3.16)
# esp-dsp is shared with the S3 firmware
if(DEFINED EXTRA_COMPONENT_DIRS)     # PlatformIO brings a component of its own
    set(COMPONENTS main __pio_env)
    set(FROM_PLATFORMIO ON)
endif()
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../firmware/components")
set(ENV{IDF_COMPONENT_MANAGER} "0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
if(NOT FROM_PLATFORMIO)
    idf_build_set_property(MINIMAL_BUILD ON)
endif()
idf_build_set_property(ESP_SDR_STREAMING OFF)
project(esp_sdr)
