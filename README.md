# Standalone ESP-IDF Project: audio_4_channel_mic_freertos

This directory is an extracted, standalone ESP-IDF project based on TinyUSB's `examples/device/audio_4_channel_mic_freertos`.

## Project layout

- `main/`: example sources (`main.c`, `usb_descriptors.c`, `tusb_config.h`)
- `components/boards`: TinyUSB Espressif board support for `espressif_s3_devkitc`
- `components/tinyusb_src`: TinyUSB stack component wiring
- `lib/tinyusb`: vendored TinyUSB repository (you provide this)

## 1) Vendor TinyUSB into `lib/tinyusb`

From this directory:

```powershell
cd lib
git clone https://github.com/hathach/tinyusb.git tinyusb
```

Or copy your existing TinyUSB checkout into `lib/tinyusb`.

## 2) Build with ESP-IDF

Use your ESP-IDF path:

```powershell
$env:IDF_PATH = 'C:\Users\Windows\esp\v5.5.1'
. $env:IDF_PATH\export.ps1
```

Then build:

```powershell
idf.py set-target esp32s3
idf.py build
```

## 3) Flash

```powershell
idf.py -p COMx flash monitor
```

## Notes

- Default board is `espressif_s3_devkitc` (`BOARD` CMake variable).
- This standalone copy intentionally disables the board neopixel define to avoid pulling an extra `led_strip` component.
