/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2026
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#ifndef AUDIO_CAPTURE_H_
#define AUDIO_CAPTURE_H_

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#include "tusb_config.h"

#ifndef CONFIG_AUDIO_CAPTURE_SAMPLE_RATE
#define CONFIG_AUDIO_CAPTURE_SAMPLE_RATE 48000
#endif

#ifndef CONFIG_AUDIO_CAPTURE_CHANNELS
#define CONFIG_AUDIO_CAPTURE_CHANNELS 4
#endif

#ifndef CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS
#define CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS 32
#endif

#ifndef CONFIG_AUDIO_CAPTURE_VALID_BITS
#define CONFIG_AUDIO_CAPTURE_VALID_BITS 24
#endif

#ifndef CONFIG_AUDIO_CAPTURE_RING_FRAMES
#define CONFIG_AUDIO_CAPTURE_RING_FRAMES 32
#endif

#ifndef CONFIG_AUDIO_CAPTURE_I2S_PORT
#define CONFIG_AUDIO_CAPTURE_I2S_PORT 0
#endif

#ifndef CONFIG_AUDIO_CAPTURE_DMA_DESC_NUM
#define CONFIG_AUDIO_CAPTURE_DMA_DESC_NUM 8
#endif

#ifndef CONFIG_AUDIO_CAPTURE_DMA_FRAME_NUM
#define CONFIG_AUDIO_CAPTURE_DMA_FRAME_NUM 240
#endif

#ifndef CONFIG_AUDIO_CAPTURE_I2S_MCLK_GPIO
#define CONFIG_AUDIO_CAPTURE_I2S_MCLK_GPIO -1
#endif

#ifndef CONFIG_AUDIO_CAPTURE_I2S_BCK_GPIO
#define CONFIG_AUDIO_CAPTURE_I2S_BCK_GPIO 10
#endif

#ifndef CONFIG_AUDIO_CAPTURE_I2S_WS_GPIO
#define CONFIG_AUDIO_CAPTURE_I2S_WS_GPIO 9
#endif

#ifndef CONFIG_AUDIO_CAPTURE_I2S_DIN_GPIO
#define CONFIG_AUDIO_CAPTURE_I2S_DIN_GPIO 11
#endif

#if (CONFIG_AUDIO_CAPTURE_SAMPLE_RATE % 1000) != 0
#error "CONFIG_AUDIO_CAPTURE_SAMPLE_RATE must be divisible by 1000 for 1 ms USB frames"
#endif

#if (CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS % 8) != 0
#error "CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS must be byte-aligned"
#endif

#if (CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS != 32)
#error "This firmware expects 32-bit I2S slots"
#endif

#if (CONFIG_AUDIO_CAPTURE_VALID_BITS > CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS)
#error "CONFIG_AUDIO_CAPTURE_VALID_BITS cannot exceed slot width"
#endif

#if (CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX != 1) && (CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX != 2) && (CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX != 4)
#error "This firmware currently supports USB channel counts of 1, 2, or 4"
#endif

#if (CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX != 2)
#error "This firmware currently supports 16-bit USB audio samples"
#endif

#define AUDIO_CAPTURE_USB_CHANNELS CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX
#define AUDIO_CAPTURE_USB_BYTES_PER_SAMPLE CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX

#define AUDIO_CAPTURE_FRAME_BYTES \
  ((CONFIG_AUDIO_CAPTURE_SAMPLE_RATE / 1000) * AUDIO_CAPTURE_USB_CHANNELS * AUDIO_CAPTURE_USB_BYTES_PER_SAMPLE)

typedef struct {
  uint32_t i2s_overruns;
  uint32_t i2s_read_timeouts;
  uint32_t i2s_read_errors;
  uint32_t captured_frames;
  uint32_t ring_high_water_bytes;
  uint32_t ring_level_bytes;
  uint32_t usb_underruns;
  uint32_t inserted_silence_frames;
  uint32_t raw_peak_left;
  uint32_t raw_peak_right;
  uint16_t usb_peak_left;
  uint16_t usb_peak_right;
  uint32_t raw_live_left;
  uint32_t raw_live_right;
  uint16_t usb_live_left;
  uint16_t usb_live_right;
} audio_capture_stats_t;

esp_err_t audio_capture_start(void);
esp_err_t audio_capture_stop(void);
void audio_capture_get_stats(audio_capture_stats_t *stats);
bool audio_capture_read_frame(uint8_t *dst, TickType_t ticks_to_wait);
void audio_capture_note_usb_underrun(void);

#endif // AUDIO_CAPTURE_H_
