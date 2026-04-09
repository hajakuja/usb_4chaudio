idf_component_register(
  SRCS "audio_capture.c" "main.c" "usb_descriptors.c"
  INCLUDE_DIRS "."
  REQUIRES boards tinyusb_src pcm1864 esp_driver_i2s esp_ringbuf
)
