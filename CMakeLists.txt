cmake_minimum_required(VERSION 3.20)

if(NOT DEFINED BOARD)
  set(BOARD espressif_s3_devkitc)
endif()

# Default RHPort mapping from TinyUSB espressif family.cmake
if(NOT DEFINED RHPORT_DEVICE)
  if(IDF_TARGET STREQUAL "esp32p4")
    set(RHPORT_DEVICE 1)
  else()
    set(RHPORT_DEVICE 0)
  endif()
endif()

if(NOT DEFINED RHPORT_HOST)
  if(IDF_TARGET STREQUAL "esp32p4")
    set(RHPORT_HOST 1)
  else()
    set(RHPORT_HOST 0)
  endif()
endif()

set(RHPORT_SPEED OPT_MODE_FULL_SPEED OPT_MODE_HIGH_SPEED)
if(NOT DEFINED RHPORT_DEVICE_SPEED)
  list(GET RHPORT_SPEED ${RHPORT_DEVICE} RHPORT_DEVICE_SPEED)
endif()
if(NOT DEFINED RHPORT_HOST_SPEED)
  list(GET RHPORT_SPEED ${RHPORT_HOST} RHPORT_HOST_SPEED)
endif()

set(EXTRA_COMPONENT_DIRS "main" "components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(audio_4_channel_mic_freertos)
