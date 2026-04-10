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

#include "audio_capture.h"

#include <limits.h>
#include <string.h>

#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "pcm1864.h"

#define AUDIO_CAPTURE_TAG "audio_capture"

#define AUDIO_CAPTURE_TASK_STACK_BYTES     8192
#define AUDIO_CAPTURE_TASK_PRIORITY         (configMAX_PRIORITIES - 4)

#define AUDIO_CAPTURE_FRAME_BYTES_ALIGNED   ((AUDIO_CAPTURE_FRAME_BYTES + 3u) & ~3u)
#define AUDIO_CAPTURE_RING_ITEM_SIZE        (AUDIO_CAPTURE_FRAME_BYTES_ALIGNED + 8u)
#define AUDIO_CAPTURE_RING_STORAGE_SIZE     (AUDIO_CAPTURE_RING_ITEM_SIZE * CONFIG_AUDIO_CAPTURE_RING_FRAMES)
#define AUDIO_CAPTURE_I2S_CHANNELS          2
#define AUDIO_CAPTURE_MS_SAMPLES            (CONFIG_AUDIO_CAPTURE_SAMPLE_RATE / 1000)
#define AUDIO_CAPTURE_I2S_FRAME_BYTES       ((CONFIG_AUDIO_CAPTURE_SAMPLE_RATE / 1000) * AUDIO_CAPTURE_I2S_CHANNELS * (CONFIG_AUDIO_CAPTURE_SLOT_WIDTH_BITS / 8))
#define AUDIO_CAPTURE_STEREO_USB_SAMPLES    (AUDIO_CAPTURE_MS_SAMPLES * AUDIO_CAPTURE_I2S_CHANNELS)

#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE && (AUDIO_CAPTURE_USB_CHANNELS != 4)
#error "Pseudo 4-channel multiplex mode requires a 4-channel USB descriptor"
#endif

static i2s_chan_handle_t s_i2s_rx_chan = NULL;
static RingbufHandle_t s_ringbuffer = NULL;
static StaticRingbuffer_t s_ringbuffer_struct;
static uint8_t s_ringbuffer_storage[AUDIO_CAPTURE_RING_STORAGE_SIZE] __attribute__((aligned(4)));

static volatile bool s_running = false;
static TaskHandle_t s_capture_task = NULL;
static audio_capture_stats_t s_stats = {0};
static int s_i2s_to_usb_shift = -1;
static int32_t s_dc_estimate[2][AUDIO_CAPTURE_I2S_CHANNELS] = {{0}};

#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE
static int16_t s_pair_usb_frames[2][AUDIO_CAPTURE_STEREO_USB_SAMPLES] = {{0}};
static bool s_pair_valid[2] = {false, false};
static pcm1864_stereo_pair_t s_active_pair = PCM1864_STEREO_PAIR_VIN12;
static uint32_t s_pair_frames_captured = 0;
static uint32_t s_pair_settle_frames_remaining = 0;
#endif

#if configSUPPORT_STATIC_ALLOCATION
// ESP-IDF FreeRTOS APIs size stacks in bytes, but static buffers are still StackType_t arrays.
static StackType_t s_capture_task_stack[AUDIO_CAPTURE_TASK_STACK_BYTES];
static StaticTask_t s_capture_task_tcb;
#endif

static gpio_num_t audio_capture_optional_gpio(int gpio_num) {
  return gpio_num >= 0 ? (gpio_num_t) gpio_num : I2S_GPIO_UNUSED;
}

static bool audio_capture_i2s_overflow_cb(i2s_chan_handle_t handle, i2s_event_data_t *event, void *user_ctx) {
  (void) handle;
  (void) event;
  (void) user_ctx;
  s_stats.i2s_overruns++;
  return false;
}

static uint32_t audio_capture_abs32(int32_t value) {
  if (value >= 0) {
    return (uint32_t) value;
  }
  if (value == INT32_MIN) {
    return (uint32_t) INT32_MAX + 1u;
  }
  return (uint32_t) (-value);
}

static uint16_t audio_capture_abs16(int16_t value) {
  if (value >= 0) {
    return (uint16_t) value;
  }
  if (value == INT16_MIN) {
    return (uint16_t) INT16_MAX + 1u;
  }
  return (uint16_t) (-value);
}

static uint8_t audio_capture_detect_shift_bits(const int32_t *samples, size_t stereo_sample_count) {
  size_t zero_lsb_count = 0;
  size_t total = stereo_sample_count * AUDIO_CAPTURE_I2S_CHANNELS;
  for (size_t i = 0; i < total; i++) {
    if ((samples[i] & 0xFF) == 0) {
      zero_lsb_count++;
    }
  }

  // Left-justified 24-bit data in 32-bit slots usually has a zero LSByte.
  return (zero_lsb_count * 4 >= total * 3) ? 16 : 8;
}

static int16_t audio_capture_convert_i2s_to_usb(int32_t sample, uint8_t shift_bits) {
  int32_t scaled = sample >> shift_bits;

  if (scaled > INT16_MAX) {
    scaled = INT16_MAX;
  } else if (scaled < INT16_MIN) {
    scaled = INT16_MIN;
  }

  return (int16_t) scaled;
}

static int32_t audio_capture_remove_dc(int32_t sample, int32_t *dc_state) {
  int64_t delta = (int64_t) sample - (int64_t) (*dc_state);
  *dc_state += (int32_t) (delta >> 8); // Slow moving-average tracker (tau ~= 5.3 ms at 48 kHz)

  int64_t centered = (int64_t) sample - (int64_t) (*dc_state);
  if (centered > INT32_MAX) {
    centered = INT32_MAX;
  } else if (centered < INT32_MIN) {
    centered = INT32_MIN;
  }
  return (int32_t) centered;
}

static void audio_capture_update_ring_stats(void) {
  UBaseType_t ring_level = 0;
  vRingbufferGetInfo(s_ringbuffer, NULL, NULL, NULL, NULL, &ring_level);
  s_stats.ring_level_bytes = (uint32_t) ring_level;
  if (s_stats.ring_level_bytes > s_stats.ring_high_water_bytes) {
    s_stats.ring_high_water_bytes = s_stats.ring_level_bytes;
  }
}

static void audio_capture_log_pcm1864_clock_status(const char *context) {
  uint8_t reg_0x28 = 0;
  uint8_t reg_0x72 = 0;
  uint8_t reg_0x73 = 0;
  uint8_t reg_0x74 = 0;

  if (pcm1864_read_reg(0x28, &reg_0x28) != ESP_OK ||
      pcm1864_read_reg(0x72, &reg_0x72) != ESP_OK ||
      pcm1864_read_reg(0x73, &reg_0x73) != ESP_OK ||
      pcm1864_read_reg(0x74, &reg_0x74) != ESP_OK) {
    ESP_LOGW(AUDIO_CAPTURE_TAG, "%s: failed to read PCM1864 clock status registers", context);
    return;
  }

  ESP_LOGI(
    AUDIO_CAPTURE_TAG,
    "%s: PCM1864 status reg0x28=0x%02X reg0x72=0x%02X reg0x73=0x%02X reg0x74=0x%02X",
    context,
    reg_0x28,
    reg_0x72,
    reg_0x73,
    reg_0x74
  );

  if (reg_0x72 == 0x00 || reg_0x74 == 0x77) {
    ESP_LOGW(
      AUDIO_CAPTURE_TAG,
      "%s: clock status indicates no valid audio clocks (check ESP32 BCK/WS output and PCM1864 slave clock input)",
      context
    );
  }
}

static esp_err_t audio_capture_init_i2s(void) {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(CONFIG_AUDIO_CAPTURE_I2S_PORT, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = CONFIG_AUDIO_CAPTURE_DMA_DESC_NUM;
  chan_cfg.dma_frame_num = CONFIG_AUDIO_CAPTURE_DMA_FRAME_NUM;
  chan_cfg.auto_clear_after_cb = false;
  chan_cfg.auto_clear_before_cb = false;

  ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, NULL, &s_i2s_rx_chan), AUDIO_CAPTURE_TAG, "i2s_new_channel failed");

  i2s_std_config_t std_cfg = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(CONFIG_AUDIO_CAPTURE_SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_32BIT,
      I2S_SLOT_MODE_STEREO
    ),
    .gpio_cfg = {
      .mclk = audio_capture_optional_gpio(CONFIG_AUDIO_CAPTURE_I2S_MCLK_GPIO),
      .bclk = CONFIG_AUDIO_CAPTURE_I2S_BCK_GPIO,
      .ws = CONFIG_AUDIO_CAPTURE_I2S_WS_GPIO,
      .dout = I2S_GPIO_UNUSED,
      .din = CONFIG_AUDIO_CAPTURE_I2S_DIN_GPIO,
      .invert_flags = {
        .mclk_inv = false,
        .bclk_inv = false,
        .ws_inv = false
      }
    }
  };

  std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  std_cfg.slot_cfg.data_bit_width = I2S_DATA_BIT_WIDTH_32BIT;
  std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
  std_cfg.slot_cfg.slot_mode = I2S_SLOT_MODE_STEREO;
  ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_rx_chan, &std_cfg), AUDIO_CAPTURE_TAG, "i2s_channel_init_std_mode failed");

  i2s_event_callbacks_t callbacks = {
    .on_recv = NULL,
    .on_recv_q_ovf = audio_capture_i2s_overflow_cb,
    .on_sent = NULL,
    .on_send_q_ovf = NULL
  };
  ESP_RETURN_ON_ERROR(i2s_channel_register_event_callback(s_i2s_rx_chan, &callbacks, NULL), AUDIO_CAPTURE_TAG, "i2s callback registration failed");

  return ESP_OK;
}

static void audio_capture_store_stereo_frame(
  const int32_t *src,
  int16_t *dst,
  size_t dc_index,
  uint32_t *raw_peak_left,
  uint32_t *raw_peak_right,
  uint16_t *usb_peak_left,
  uint16_t *usb_peak_right
) {
  for (size_t i = 0; i < AUDIO_CAPTURE_MS_SAMPLES; i++) {
    int32_t raw_left = src[2 * i + 0];
    int32_t raw_right = src[2 * i + 1];
    int32_t centered_left = audio_capture_remove_dc(raw_left, &s_dc_estimate[dc_index][0]);
    int32_t centered_right = audio_capture_remove_dc(raw_right, &s_dc_estimate[dc_index][1]);
    uint32_t abs_raw_left = audio_capture_abs32(raw_left);
    uint32_t abs_raw_right = audio_capture_abs32(raw_right);

    int16_t left = audio_capture_convert_i2s_to_usb(centered_left, (uint8_t) s_i2s_to_usb_shift);
    int16_t right = audio_capture_convert_i2s_to_usb(centered_right, (uint8_t) s_i2s_to_usb_shift);
    uint16_t abs_usb_left = audio_capture_abs16(left);
    uint16_t abs_usb_right = audio_capture_abs16(right);

    dst[2 * i + 0] = left;
    dst[2 * i + 1] = right;

    if (abs_raw_left > *raw_peak_left) {
      *raw_peak_left = abs_raw_left;
    }
    if (abs_raw_right > *raw_peak_right) {
      *raw_peak_right = abs_raw_right;
    }
    if (abs_usb_left > *usb_peak_left) {
      *usb_peak_left = abs_usb_left;
    }
    if (abs_usb_right > *usb_peak_right) {
      *usb_peak_right = abs_usb_right;
    }
  }
}

#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE
static void audio_capture_build_multiplexed_usb_frame(int16_t *dst) {
  const int16_t *pair12 = s_pair_valid[0] ? s_pair_usb_frames[0] : NULL;
  const int16_t *pair34 = s_pair_valid[1] ? s_pair_usb_frames[1] : NULL;

  for (size_t i = 0; i < AUDIO_CAPTURE_MS_SAMPLES; i++) {
    dst[4 * i + 0] = pair12 ? pair12[2 * i + 0] : 0;
    dst[4 * i + 1] = pair12 ? pair12[2 * i + 1] : 0;
    dst[4 * i + 2] = pair34 ? pair34[2 * i + 0] : 0;
    dst[4 * i + 3] = pair34 ? pair34[2 * i + 1] : 0;
  }
}

static esp_err_t audio_capture_switch_pair(pcm1864_stereo_pair_t next_pair) {
  ESP_RETURN_ON_ERROR(pcm1864_select_stereo_pair(next_pair), AUDIO_CAPTURE_TAG, "pcm1864_select_stereo_pair failed");
  s_active_pair = next_pair;
  s_pair_frames_captured = 0;
  s_pair_settle_frames_remaining = CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_SETTLE_FRAMES;
  return ESP_OK;
}
#endif

static void audio_capture_task(void *param) {
  (void) param;

  uint8_t i2s_frame[AUDIO_CAPTURE_I2S_FRAME_BYTES];
  uint8_t usb_frame[AUDIO_CAPTURE_FRAME_BYTES];
  bool logged_no_clock_hint = false;
  bool logged_shift_hint = false;
  bool logged_dc_hint = false;

  while (s_running) {
    size_t bytes_read = 0;
    esp_err_t err = i2s_channel_read(s_i2s_rx_chan, i2s_frame, sizeof(i2s_frame), &bytes_read, pdMS_TO_TICKS(100));
    if (!s_running) {
      break;
    }

    if (err == ESP_ERR_TIMEOUT) {
      s_stats.i2s_read_timeouts++;
      if (!logged_no_clock_hint && s_stats.i2s_read_timeouts >= 10 && s_stats.captured_frames == 0) {
        ESP_LOGW(
          AUDIO_CAPTURE_TAG,
          "No I2S frames received yet. Check BCK/WS/DIN wiring and ensure PCM1864 is in slave mode."
        );
        audio_capture_log_pcm1864_clock_status("timeout-diagnostic");
        logged_no_clock_hint = true;
      }
      continue;
    }

    if (err != ESP_OK) {
      s_stats.i2s_read_errors++;
      ESP_LOGW(AUDIO_CAPTURE_TAG, "i2s read failed: %s", esp_err_to_name(err));
      continue;
    }

    if (bytes_read != sizeof(i2s_frame)) {
      continue;
    }

    {
      const int32_t *src = (const int32_t *) i2s_frame;
      int16_t *dst = (int16_t *) usb_frame;
      uint32_t raw_peak_left = 0;
      uint32_t raw_peak_right = 0;
      uint16_t usb_peak_left = 0;
      uint16_t usb_peak_right = 0;

      if (s_i2s_to_usb_shift < 0) {
        s_i2s_to_usb_shift = (int) audio_capture_detect_shift_bits(src, AUDIO_CAPTURE_MS_SAMPLES);
      }

      if (!logged_shift_hint) {
        ESP_LOGI(AUDIO_CAPTURE_TAG, "I2S sample alignment detected: right shift by %d bit(s) for USB conversion", s_i2s_to_usb_shift);
        logged_shift_hint = true;
      }
      if (!logged_dc_hint) {
        ESP_LOGI(AUDIO_CAPTURE_TAG, "USB path DC offset removal enabled (per-channel adaptive centering)");
#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE
        ESP_LOGI(
          AUDIO_CAPTURE_TAG,
          "Pseudo-4ch multiplex enabled: USB ch0/1 <= VIN1/2, ch2/3 <= VIN3/4, hold=%d ms, settle=%d frame(s)",
          CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_HOLD_FRAMES,
          CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_SETTLE_FRAMES
        );
#endif
        logged_dc_hint = true;
      }

#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE
      {
        size_t pair_index = (s_active_pair == PCM1864_STEREO_PAIR_VIN34) ? 1u : 0u;

        if (s_pair_settle_frames_remaining > 0) {
          s_pair_settle_frames_remaining--;
        } else {
          audio_capture_store_stereo_frame(
            src,
            s_pair_usb_frames[pair_index],
            pair_index,
            &raw_peak_left,
            &raw_peak_right,
            &usb_peak_left,
            &usb_peak_right
          );
          s_pair_valid[pair_index] = true;
          s_pair_frames_captured++;
        }

        audio_capture_build_multiplexed_usb_frame(dst);

        if (s_pair_frames_captured >= CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_HOLD_FRAMES) {
          pcm1864_stereo_pair_t next_pair = (s_active_pair == PCM1864_STEREO_PAIR_VIN12) ? PCM1864_STEREO_PAIR_VIN34 : PCM1864_STEREO_PAIR_VIN12;
          if (audio_capture_switch_pair(next_pair) != ESP_OK) {
            ESP_LOGW(AUDIO_CAPTURE_TAG, "failed to switch pseudo-4ch capture pair");
          }
        }
      }
#else
      int16_t pair_frame[AUDIO_CAPTURE_STEREO_USB_SAMPLES];
      audio_capture_store_stereo_frame(src, pair_frame, 0, &raw_peak_left, &raw_peak_right, &usb_peak_left, &usb_peak_right);

      for (size_t i = 0; i < AUDIO_CAPTURE_MS_SAMPLES; i++) {
#if (AUDIO_CAPTURE_USB_CHANNELS == 4)
        dst[4 * i + 0] = pair_frame[2 * i + 0];
        dst[4 * i + 1] = pair_frame[2 * i + 1];
        dst[4 * i + 2] = pair_frame[2 * i + 0];
        dst[4 * i + 3] = pair_frame[2 * i + 1];
#elif (AUDIO_CAPTURE_USB_CHANNELS == 2)
        dst[2 * i + 0] = pair_frame[2 * i + 0];
        dst[2 * i + 1] = pair_frame[2 * i + 1];
#else
        dst[i] = pair_frame[2 * i + 0];
#endif
      }
#endif

      if (raw_peak_left > s_stats.raw_peak_left) {
        s_stats.raw_peak_left = raw_peak_left;
      }
      if (raw_peak_right > s_stats.raw_peak_right) {
        s_stats.raw_peak_right = raw_peak_right;
      }
      if (usb_peak_left > s_stats.usb_peak_left) {
        s_stats.usb_peak_left = usb_peak_left;
      }
      if (usb_peak_right > s_stats.usb_peak_right) {
        s_stats.usb_peak_right = usb_peak_right;
      }
      s_stats.raw_live_left = raw_peak_left;
      s_stats.raw_live_right = raw_peak_right;
      s_stats.usb_live_left = usb_peak_left;
      s_stats.usb_live_right = usb_peak_right;
    }

    if (xRingbufferSend(s_ringbuffer, usb_frame, sizeof(usb_frame), 0) != pdTRUE) {
      // Drop the oldest frame to keep stream latency bounded.
      size_t dropped_size = 0;
      void *dropped_frame = xRingbufferReceive(s_ringbuffer, &dropped_size, 0);
      if (dropped_frame != NULL) {
        vRingbufferReturnItem(s_ringbuffer, dropped_frame);
        (void) xRingbufferSend(s_ringbuffer, usb_frame, sizeof(usb_frame), 0);
      }
    }

    s_stats.captured_frames++;
    audio_capture_update_ring_stats();
  }

  s_capture_task = NULL;
  vTaskDelete(NULL);
}

esp_err_t audio_capture_start(void) {
  esp_err_t ret = ESP_OK;

  if (s_running) {
    return ESP_OK;
  }

  memset(&s_stats, 0, sizeof(s_stats));
  s_i2s_to_usb_shift = -1;
  memset(s_dc_estimate, 0, sizeof(s_dc_estimate));
#if CONFIG_AUDIO_CAPTURE_PSEUDO_4CH_MULTIPLEX_ENABLE
  memset(s_pair_usb_frames, 0, sizeof(s_pair_usb_frames));
  s_pair_valid[0] = false;
  s_pair_valid[1] = false;
  s_active_pair = PCM1864_STEREO_PAIR_VIN12;
  s_pair_frames_captured = 0;
  s_pair_settle_frames_remaining = 0;
#endif

  s_ringbuffer = xRingbufferCreateStatic(
    sizeof(s_ringbuffer_storage),
    RINGBUF_TYPE_NOSPLIT,
    s_ringbuffer_storage,
    &s_ringbuffer_struct
  );
  ESP_RETURN_ON_FALSE(s_ringbuffer != NULL, ESP_ERR_NO_MEM, AUDIO_CAPTURE_TAG, "ringbuffer creation failed");

  ESP_GOTO_ON_ERROR(pcm1864_init(), err_pcm, AUDIO_CAPTURE_TAG, "pcm1864_init failed");
  ESP_GOTO_ON_ERROR(pcm1864_configure_i2s_2ch_24in32_slave(), err_pcm_cfg, AUDIO_CAPTURE_TAG, "pcm1864 configure failed");

  {
    uint8_t reg_0b = 0;
    uint8_t reg_0c = 0;
    uint8_t reg_20 = 0;
    uint8_t reg_01 = 0;
    uint8_t reg_02 = 0;
    ESP_GOTO_ON_ERROR(pcm1864_read_reg(0x0B, &reg_0b), err_i2s, AUDIO_CAPTURE_TAG, "pcm1864 readback 0x0B failed");
    ESP_GOTO_ON_ERROR(pcm1864_read_reg(0x0C, &reg_0c), err_i2s, AUDIO_CAPTURE_TAG, "pcm1864 readback 0x0C failed");
    ESP_GOTO_ON_ERROR(pcm1864_read_reg(0x20, &reg_20), err_i2s, AUDIO_CAPTURE_TAG, "pcm1864 readback 0x20 failed");
    ESP_GOTO_ON_ERROR(pcm1864_read_reg(0x01, &reg_01), err_i2s, AUDIO_CAPTURE_TAG, "pcm1864 readback 0x01 failed");
    ESP_GOTO_ON_ERROR(pcm1864_read_reg(0x02, &reg_02), err_i2s, AUDIO_CAPTURE_TAG, "pcm1864 readback 0x02 failed");
    ESP_LOGI(
      AUDIO_CAPTURE_TAG,
      "PCM1864 readback: reg0x0B=0x%02X reg0x0C=0x%02X reg0x20=0x%02X gainL=0x%02X gainR=0x%02X",
      reg_0b,
      reg_0c,
      reg_20,
      reg_01,
      reg_02
    );
    audio_capture_log_pcm1864_clock_status("startup");
  }

  ESP_GOTO_ON_ERROR(audio_capture_init_i2s(), err_i2s, AUDIO_CAPTURE_TAG, "audio_capture_init_i2s failed");
  ESP_GOTO_ON_ERROR(i2s_channel_enable(s_i2s_rx_chan), err_i2s_enable, AUDIO_CAPTURE_TAG, "i2s_channel_enable failed");

  s_running = true;

#if configSUPPORT_STATIC_ALLOCATION
  s_capture_task = xTaskCreateStatic(
    audio_capture_task,
    "audio_cap",
    AUDIO_CAPTURE_TASK_STACK_BYTES,
    NULL,
    AUDIO_CAPTURE_TASK_PRIORITY,
    s_capture_task_stack,
    &s_capture_task_tcb
  );
  ESP_GOTO_ON_FALSE(s_capture_task != NULL, ESP_ERR_NO_MEM, err_task, AUDIO_CAPTURE_TAG, "capture task creation failed");
#else
  BaseType_t created = xTaskCreate(
    audio_capture_task,
    "audio_cap",
    AUDIO_CAPTURE_TASK_STACK_BYTES,
    NULL,
    AUDIO_CAPTURE_TASK_PRIORITY,
    &s_capture_task
  );
  ESP_GOTO_ON_FALSE(created == pdPASS, ESP_ERR_NO_MEM, err_task, AUDIO_CAPTURE_TAG, "capture task creation failed");
#endif

  return ESP_OK;

err_task:
  s_running = false;
  (void) i2s_channel_disable(s_i2s_rx_chan);
err_i2s_enable:
  (void) i2s_del_channel(s_i2s_rx_chan);
  s_i2s_rx_chan = NULL;
err_i2s:
err_pcm_cfg:
  (void) pcm1864_deinit();
err_pcm:
  if (s_ringbuffer != NULL) {
    vRingbufferDelete(s_ringbuffer);
    s_ringbuffer = NULL;
  }
  return ret;
}

esp_err_t audio_capture_stop(void) {
  s_running = false;

  if (s_capture_task != NULL) {
    vTaskDelete(s_capture_task);
    s_capture_task = NULL;
  }

  if (s_i2s_rx_chan != NULL) {
    (void) i2s_channel_disable(s_i2s_rx_chan);
    (void) i2s_del_channel(s_i2s_rx_chan);
    s_i2s_rx_chan = NULL;
  }

  if (s_ringbuffer != NULL) {
    vRingbufferDelete(s_ringbuffer);
    s_ringbuffer = NULL;
  }

  return pcm1864_deinit();
}

void audio_capture_get_stats(audio_capture_stats_t *stats) {
  if (stats == NULL) {
    return;
  }

  if (s_ringbuffer != NULL) {
    audio_capture_update_ring_stats();
  }

  *stats = s_stats;
}

bool audio_capture_read_frame(uint8_t *dst, TickType_t ticks_to_wait) {
  size_t item_size = 0;
  void *item = NULL;

  if (dst == NULL || s_ringbuffer == NULL) {
    return false;
  }

  item = xRingbufferReceive(s_ringbuffer, &item_size, ticks_to_wait);
  if (item == NULL) {
    return false;
  }

  if (item_size != AUDIO_CAPTURE_FRAME_BYTES) {
    vRingbufferReturnItem(s_ringbuffer, item);
    return false;
  }

  memcpy(dst, item, AUDIO_CAPTURE_FRAME_BYTES);
  vRingbufferReturnItem(s_ringbuffer, item);
  audio_capture_update_ring_stats();
  return true;
}

void audio_capture_note_usb_underrun(void) {
  s_stats.usb_underruns++;
  s_stats.inserted_silence_frames++;
}
