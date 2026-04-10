# Standalone ESP-IDF Project: audio_4_channel_mic_freertos

This directory is an extracted, standalone ESP-IDF project based on TinyUSB's `examples/device/audio_4_channel_mic_freertos`.

It now builds and runs on ESP-IDF `v6.0` on this Raspberry Pi, flashes to an ESP32-S3, enumerates as a 4-channel USB microphone, and streams real PCM1864-captured audio instead of the original synthetic test pattern.

The current firmware is using a pseudo-4-channel multiplex mode. The PCM1864 still feeds only a stereo I2S stream into the ESP32-S3, but the firmware alternates the codec routing between `VIN1/VIN2` and `VIN3/VIN4` and publishes the latest captured stereo frame from each pair as USB channels `0/1` and `2/3`. This is useful for testing all four analog inputs over USB, but it is not true simultaneous 4-channel capture because the two channel pairs come from different moments in time.

## What changed

These are the changes that were required to get the project working end-to-end.

### ESP-IDF 6.0 migration

- [components/boards/CMakeLists.txt](components/boards/CMakeLists.txt)
  - Removed the old dependency on the legacy built-in `usb` component.
  - Switched the board shim to the split ESP-IDF 6.0 driver components:
    - `esp_driver_gpio`
    - `esp_driver_uart`
    - `esp_hw_support`

- [components/boards/family.c](components/boards/family.c)
  - Kept the ESP32-S2/S3 USB PHY bring-up path compatible with newer ESP-IDF releases.
  - Preserved the newer USB PHY init/error handling.
  - Updated `board_putchar()` to return `int`, matching newer TinyUSB board API expectations.

- [sdkconfig.defaults](sdkconfig.defaults)
  - Cleaned up defaults so the project config stays stable under ESP-IDF 6.0.
  - Added the working PCM1864/I2S pin configuration so a fresh configure uses the real hardware wiring.

### USB audio runtime fix

- [lib/tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c](lib/tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c)
  - On ESP32 DWC2, do **not** enable `GINTMSK_IISOIXFRM`.
  - Without this change, Linux could enumerate the device, but isochronous IN streaming was unstable and capture failed immediately.

The actual fix is:

```c
dwc2->gintmsk |= GINTMSK_OTGINT | GINTMSK_OEPINT | GINTMSK_IEPINT;
#ifndef TUP_USBIP_DWC2_ESP32
dwc2->gintmsk |= GINTMSK_IISOIXFRM;
#endif
```

### Switch from synthetic audio to real PCM capture

- [main/Kconfig.projbuild](main/Kconfig.projbuild)
  - Changed `AUDIO_USB_TEST_TONE_ENABLE` default from `y` to `n`.
  - Added pseudo-4-channel multiplex controls for pair hold time and post-switch settling.

- `sdkconfig`
  - Disabled `CONFIG_AUDIO_USB_TEST_TONE_ENABLE`.
  - Applied the working PCM1864 and I2S pin mapping.
  - Enabled pseudo-4-channel multiplex mode with the slower verified cadence:
    - hold each stereo pair for `24` USB frames
    - discard `2` captured frames after each pair switch

- [main/audio_capture.c](main/audio_capture.c)
  - Fixed a static FreeRTOS task stack sizing bug on the real capture path.
  - ESP-IDF sizes task stacks in bytes, but the static stack buffer still needs that many `StackType_t` entries.
  - Added the pseudo-4-channel multiplex path that caches the latest `VIN1/2` and `VIN3/4` stereo frames and assembles them into the 4 USB channels.

- [components/pcm1864/pcm1864.c](components/pcm1864/pcm1864.c)
  - Added runtime stereo-pair routing so the firmware can switch the PCM1864 serial output between `VIN1/VIN2` and `VIN3/VIN4` while streaming.

## Working hardware configuration

The current verified wiring/config is:

```ini
CONFIG_PCM1864_I2C_PORT=0
CONFIG_PCM1864_I2C_ADDR=0x4A
CONFIG_PCM1864_I2C_SDA_GPIO=8
CONFIG_PCM1864_I2C_SCL_GPIO=9
CONFIG_PCM1864_I2C_SPEED_HZ=400000
CONFIG_PCM1864_PGA_GAIN=0x20
CONFIG_AUDIO_CAPTURE_I2S_PORT=0
CONFIG_AUDIO_CAPTURE_I2S_BCK_GPIO=5
CONFIG_AUDIO_CAPTURE_I2S_WS_GPIO=6
CONFIG_AUDIO_CAPTURE_I2S_DIN_GPIO=7
CONFIG_AUDIO_CAPTURE_I2S_MCLK_GPIO=-1
```

The firmware is configured for:

- PCM1864 on I2C port `0`
- I2S RX on port `0`
- 48 kHz capture
- 24-bit samples in 32-bit I2S slots
- 4-channel USB output
- test tone disabled
- pseudo-4-channel multiplex enabled
- multiplex cadence set to `24` held USB frames and `2` discarded settle frames

## Project layout

- `main/`: example app sources (`main.c`, `audio_capture.c`, `usb_descriptors.c`, `tusb_config.h`)
- `components/boards`: TinyUSB Espressif board support for `espressif_s3_devkitc`
- `components/pcm1864`: PCM1864 I2C configuration helper
- `components/tinyusb_src`: TinyUSB stack component wiring
- `lib/tinyusb`: vendored TinyUSB repository

## 1) Vendor TinyUSB into `lib/tinyusb`

From this directory:

```bash
cd lib
git clone https://github.com/hathach/tinyusb.git tinyusb
```

Or copy your existing TinyUSB checkout into `lib/tinyusb`.

## 2) Activate ESP-IDF 6.0

On this Raspberry Pi, use the installed ESP-IDF environment:

```bash
source ~/.espressif/tools/activate_idf_v6.0.sh
```

## 3) Build

For a fresh build directory:

```bash
idf.py set-target esp32s3
idf.py build
```

For later rebuilds:

```bash
idf.py build
```

## 4) Flash

This setup was flashed using the external serial adapter on `/dev/ttyACM0`:

```bash
idf.py -p /dev/ttyACM0 flash
```

Or flash and monitor in one step:

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

## 5) USB device behavior

There are two different USB paths involved:

- `/dev/ttyACM0`
  - External USB serial adapter used for flashing and UART logs.

- Native ESP32-S3 USB port
  - Enumerates first as Espressif USB/JTAG/serial during reset, then comes back as:
    - `cafe:4010 PaniRCorp MicNode_4_Ch`

After flashing or reset, give the native USB side about 5 seconds to re-enumerate before probing audio.

## 6) Verify the USB microphone

Check that Linux sees the device:

```bash
lsusb
arecord -l
```

Expected capture device:

```text
card 2: MicNode4Ch [MicNode_4_Ch], device 0: USB Audio [USB Audio]
```

The card number can change, so always confirm with `arecord -l`.

## 7) Record audio

Record 10 seconds:

```bash
arecord -D hw:2,0 -f S16_LE -r 48000 -c 4 -d 10 out.wav
```

Record until `Ctrl+C`:

```bash
arecord -D hw:2,0 -f S16_LE -r 48000 -c 4 out.wav
```

In the current pseudo-4-channel firmware:

- USB channels `0/1` carry the latest captured `VIN1/VIN2` stereo pair
- USB channels `2/3` carry the latest captured `VIN3/VIN4` stereo pair
- the two pairs are not sampled at exactly the same moment

## 8) Probe from Python

The host probe script works with the active ESP-IDF Python environment by telling `uv` to use it:

```bash
uv run --active host_audio_probe.py
```

Expected behavior:

- finds `MicNode_4_Ch: USB Audio (hw:2,0)`
- opens it successfully
- captures a `(96000, 4)` int16 buffer
- shows non-identical channel pairs rather than the old duplicated `L,R,L,R` pattern

## 9) Debugging and troubleshooting

### If the board builds but no USB audio device appears

Check:

- [lib/tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c](lib/tinyusb/src/portable/synopsys/dwc2/dcd_dwc2.c) still contains the ESP32 `GINTMSK_IISOIXFRM` guard.
- Native USB cable/port is connected.
- Wait a few seconds after flashing for re-enumeration.

Useful commands:

```bash
lsusb
dmesg | tail -n 80
arecord -l
```

### If the app starts but real capture does not

Watch the external UART:

```bash
source ~/.espressif/tools/activate_idf_v6.0.sh
python $IDF_PATH/tools/idf_monitor.py -p /dev/ttyACM0 -b 115200 build/audio_4_channel_mic_freertos.elf
```

Important boot messages:

- `audio source: pcm1864 capture`
- `PCM1864 readback: ...`

If you instead see:

- `I2C scan found no responsive 7-bit addresses on port 0`
- `PCM1864 probe failed ...`

then the PCM1864 is not reachable on the configured `SDA/SCL` pins or address.

### If capture falls back to the old synthetic-looking pattern

Check that test tone is disabled:

```bash
grep AUDIO_USB_TEST_TONE_ENABLE sdkconfig
```

Expected:

```bash
# CONFIG_AUDIO_USB_TEST_TONE_ENABLE is not set
```

### If channels 0/1 and 2/3 look identical again

Check that pseudo-4-channel multiplex mode is still enabled and using the slower cadence:

```bash
grep AUDIO_CAPTURE_PSEUDO_4CH_ sdkconfig
```

Expected:

```bash
CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE=y
CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_HOLD_FRAMES=24
CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_SETTLE_FRAMES=2
```

## Notes

- Default board is `espressif_s3_devkitc` (`BOARD` CMake variable).
- This standalone copy intentionally disables the board neopixel define to avoid pulling an extra `led_strip` component.
- ESP-IDF 6.0 no longer provides the legacy built-in `usb` component; this project is wired to the split ESP-IDF 6.0 driver components instead.
- The current implementation does not provide true simultaneous 4-channel capture. It time-multiplexes two stereo pairs into the 4 USB channels for testing.
- A true 4-channel PCM1864 path was investigated, but the current board wiring only exposes a single serial data input to the ESP32-S3, and the attempted single-line TDM path did not produce valid audio on this hardware.
