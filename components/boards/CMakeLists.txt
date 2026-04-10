set(hw_dir "${CMAKE_CURRENT_LIST_DIR}/../../lib/tinyusb/hw")

idf_component_register(
  SRCS family.c
  INCLUDE_DIRS "." ${BOARD} ${hw_dir}
  PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_hw_support
  REQUIRES tinyusb_src
)
