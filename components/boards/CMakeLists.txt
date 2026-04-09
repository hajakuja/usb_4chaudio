set(hw_dir "${CMAKE_CURRENT_LIST_DIR}/../../lib/tinyusb/hw")

idf_component_register(
  SRCS family.c
  INCLUDE_DIRS "." ${BOARD} ${hw_dir}
  PRIV_REQUIRES driver usb
  REQUIRES tinyusb_src
)
