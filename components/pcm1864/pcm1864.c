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

#include "pcm1864.h"

#include <stdbool.h>
#include <stdio.h>

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define PCM1864_TAG "pcm1864"

#ifndef CONFIG_PCM1864_I2C_PORT
#define CONFIG_PCM1864_I2C_PORT 0
#endif

#ifndef CONFIG_PCM1864_I2C_ADDR
#define CONFIG_PCM1864_I2C_ADDR 0x4A
#endif

#ifndef CONFIG_PCM1864_I2C_SDA_GPIO
#define CONFIG_PCM1864_I2C_SDA_GPIO 1
#endif

#ifndef CONFIG_PCM1864_I2C_SCL_GPIO
#define CONFIG_PCM1864_I2C_SCL_GPIO 2
#endif

#ifndef CONFIG_PCM1864_I2C_SPEED_HZ
#define CONFIG_PCM1864_I2C_SPEED_HZ 100000
#endif

#ifndef CONFIG_PCM1864_PGA_GAIN
#define CONFIG_PCM1864_PGA_GAIN 0x00
#endif

#define PCM1864_I2C_TIMEOUT_MS            100

#define PCM1864_REG_PAGE_SELECT           0x00
#define PCM1864_REG_PGA_CH1_L             0x01
#define PCM1864_REG_PGA_CH1_R             0x02
#define PCM1864_REG_PGA_CH2_L             0x03
#define PCM1864_REG_PGA_CH2_R             0x04
#define PCM1864_REG_ADC1_INPUT_SEL_L      0x06
#define PCM1864_REG_ADC1_INPUT_SEL_R      0x07
#define PCM1864_REG_ADC2_INPUT_SEL_L      0x08
#define PCM1864_REG_ADC2_INPUT_SEL_R      0x09
#define PCM1864_REG_PCM_CFG               0x0B
#define PCM1864_REG_TDM_TX_SEL            0x0C
#define PCM1864_REG_CLK_MODE              0x20
#define PCM1864_REG_PWR_CTRL              0x70
#define PCM1864_REG_DSP_CTRL              0x71

#define PCM1864_PWR_CTRL_RUN              0x70
#define PCM1864_CLK_MODE_MST_MODE_BIT     (1u << 4)
#define PCM1864_DSP_CTRL_2CH_BIT          (1u << 7)
#define PCM1864_DSP_CTRL_FILTER_BIT       (1u << 5)

// Input routing values from PCM1864 register tables for single-ended VINx.
#define PCM1864_ADC1_INPUT_SEL_L_DEFAULT  0x41
#define PCM1864_ADC1_INPUT_SEL_R_DEFAULT  0x42
#define PCM1864_ADC2_INPUT_SEL_L_DEFAULT  0x44
#define PCM1864_ADC2_INPUT_SEL_R_DEFAULT  0x48

#define PCM1864_PGA_GAIN_DEFAULT          ((uint8_t) CONFIG_PCM1864_PGA_GAIN)

// Register 0x0B fields:
//   bit4 TDM_LRCK_MODE=0 (50% duty cycle LRCK/frame-sync)
//   bit3:2 TX_WLEN=00 (32-bit slots)
//   bit1:0 FMT=00 (I2S) or 11 (TDM/DSP)
#define PCM1864_REG_0B_I2S_24IN32         0x00
// Register 0x0C:
//   TDM_OSEL=00 keeps stereo I2S, 01 emits ch1L/ch1R/ch2L/ch2R on DOUT1.
#define PCM1864_REG_0C_STD_I2S            0x00

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_i2c_dev = NULL;
static bool s_owns_i2c_bus = false;

static esp_err_t pcm1864_write_reg(uint8_t reg_addr, uint8_t value);
esp_err_t pcm1864_select_stereo_pair(pcm1864_stereo_pair_t pair);

static void pcm1864_log_i2c_scan(void) {
  char found_devices[256] = {0};
  size_t used = 0;
  int found_count = 0;

  for (uint16_t addr = 0x03; addr <= 0x77; addr++) {
    if (i2c_master_probe(s_i2c_bus, addr, 10) == ESP_OK) {
      int written = snprintf(found_devices + used, sizeof(found_devices) - used, "0x%02X ", addr);
      if (written > 0) {
        used += (size_t) written;
        if (used >= sizeof(found_devices)) {
          used = sizeof(found_devices) - 1;
          break;
        }
      }
      found_count++;
    }
  }

  if (found_count == 0) {
    ESP_LOGW(PCM1864_TAG, "I2C scan found no responsive 7-bit addresses on port %d", CONFIG_PCM1864_I2C_PORT);
  } else {
    ESP_LOGW(PCM1864_TAG, "I2C scan found %d device(s): %s", found_count, found_devices);
  }
}

static esp_err_t pcm1864_select_page_zero(void) {
  uint8_t tx_buf[2] = {PCM1864_REG_PAGE_SELECT, 0x00};
  return i2c_master_transmit(s_i2c_dev, tx_buf, sizeof(tx_buf), PCM1864_I2C_TIMEOUT_MS);
}

static esp_err_t pcm1864_set_serial_stereo_inputs(uint8_t left_sel, uint8_t right_sel) {
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC1_INPUT_SEL_L, left_sel), PCM1864_TAG, "ADC1L routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC1_INPUT_SEL_R, right_sel), PCM1864_TAG, "ADC1R routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH1_L, left_sel ? PCM1864_PGA_GAIN_DEFAULT : 0x00), PCM1864_TAG, "PGA CH1L gain write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH1_R, right_sel ? PCM1864_PGA_GAIN_DEFAULT : 0x00), PCM1864_TAG, "PGA CH1R gain write failed");
  return ESP_OK;
}

static esp_err_t pcm1864_apply_input_routing_and_gain(void) {
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC1_INPUT_SEL_L, PCM1864_ADC1_INPUT_SEL_L_DEFAULT), PCM1864_TAG, "ADC1L routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC1_INPUT_SEL_R, PCM1864_ADC1_INPUT_SEL_R_DEFAULT), PCM1864_TAG, "ADC1R routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC2_INPUT_SEL_L, PCM1864_ADC2_INPUT_SEL_L_DEFAULT), PCM1864_TAG, "ADC2L routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_ADC2_INPUT_SEL_R, PCM1864_ADC2_INPUT_SEL_R_DEFAULT), PCM1864_TAG, "ADC2R routing write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH1_L, PCM1864_PGA_GAIN_DEFAULT), PCM1864_TAG, "PGA CH1L gain write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH1_R, PCM1864_PGA_GAIN_DEFAULT), PCM1864_TAG, "PGA CH1R gain write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH2_L, PCM1864_PGA_GAIN_DEFAULT), PCM1864_TAG, "PGA CH2L gain write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PGA_CH2_R, PCM1864_PGA_GAIN_DEFAULT), PCM1864_TAG, "PGA CH2R gain write failed");
  return ESP_OK;
}

static esp_err_t pcm1864_force_clock_slave_mode(void) {
  uint8_t clk_mode = 0;

  ESP_RETURN_ON_ERROR(pcm1864_read_reg(PCM1864_REG_CLK_MODE, &clk_mode), PCM1864_TAG, "register 0x20 read failed");
  clk_mode &= (uint8_t) ~PCM1864_CLK_MODE_MST_MODE_BIT;
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_CLK_MODE, clk_mode), PCM1864_TAG, "register 0x20 write failed");
  return ESP_OK;
}

static esp_err_t pcm1864_configure_processing_mode(bool two_channel_mode) {
  uint8_t dsp_ctrl = 0;

  ESP_RETURN_ON_ERROR(pcm1864_read_reg(PCM1864_REG_DSP_CTRL, &dsp_ctrl), PCM1864_TAG, "register 0x71 read failed");
  if (two_channel_mode) {
    dsp_ctrl |= PCM1864_DSP_CTRL_2CH_BIT;
  } else {
    dsp_ctrl &= (uint8_t) ~PCM1864_DSP_CTRL_2CH_BIT;
  }
  dsp_ctrl &= (uint8_t) ~PCM1864_DSP_CTRL_FILTER_BIT;
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_DSP_CTRL, dsp_ctrl), PCM1864_TAG, "register 0x71 write failed");
  return ESP_OK;
}

static esp_err_t pcm1864_write_reg(uint8_t reg_addr, uint8_t value) {
  uint8_t tx_buf[2] = {reg_addr, value};
  return i2c_master_transmit(s_i2c_dev, tx_buf, sizeof(tx_buf), PCM1864_I2C_TIMEOUT_MS);
}

esp_err_t pcm1864_read_reg(uint8_t reg_addr, uint8_t *value) {
  ESP_RETURN_ON_FALSE(s_i2c_dev != NULL, ESP_ERR_INVALID_STATE, PCM1864_TAG, "device not initialized");
  ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, PCM1864_TAG, "value pointer is null");
  return i2c_master_transmit_receive(s_i2c_dev, &reg_addr, 1, value, 1, PCM1864_I2C_TIMEOUT_MS);
}

esp_err_t pcm1864_init(void) {
  esp_err_t err = ESP_OK;

  if (s_i2c_dev != NULL) {
    return ESP_OK;
  }

  i2c_master_bus_config_t bus_cfg = {
    .i2c_port = CONFIG_PCM1864_I2C_PORT,
    .sda_io_num = CONFIG_PCM1864_I2C_SDA_GPIO,
    .scl_io_num = CONFIG_PCM1864_I2C_SCL_GPIO,
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .intr_priority = 0,
    .trans_queue_depth = 0,
    .flags = {
      .enable_internal_pullup = true,
      .allow_pd = false
    }
  };

  err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
  if (err == ESP_ERR_INVALID_STATE) {
    ESP_RETURN_ON_ERROR(i2c_master_get_bus_handle(CONFIG_PCM1864_I2C_PORT, &s_i2c_bus), PCM1864_TAG, "failed to fetch existing I2C bus");
    s_owns_i2c_bus = false;
  } else {
    ESP_RETURN_ON_ERROR(err, PCM1864_TAG, "failed to create I2C bus");
    s_owns_i2c_bus = true;
  }

  uint16_t detected_addr = CONFIG_PCM1864_I2C_ADDR;
  err = i2c_master_probe(s_i2c_bus, detected_addr, PCM1864_I2C_TIMEOUT_MS);
  if (err != ESP_OK) {
    uint16_t alt_addr = (detected_addr == 0x4A) ? 0x4B : ((detected_addr == 0x4B) ? 0x4A : detected_addr);
    if (alt_addr != detected_addr && i2c_master_probe(s_i2c_bus, alt_addr, PCM1864_I2C_TIMEOUT_MS) == ESP_OK) {
      ESP_LOGW(PCM1864_TAG, "configured address 0x%02X not found, using 0x%02X", detected_addr, alt_addr);
      detected_addr = alt_addr;
    } else {
      pcm1864_log_i2c_scan();
      ESP_LOGE(PCM1864_TAG, "PCM1864 probe failed on SDA=%d SCL=%d addr=0x%02X", CONFIG_PCM1864_I2C_SDA_GPIO, CONFIG_PCM1864_I2C_SCL_GPIO, CONFIG_PCM1864_I2C_ADDR);
      return err;
    }
  }

  i2c_device_config_t dev_cfg = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = detected_addr,
    .scl_speed_hz = CONFIG_PCM1864_I2C_SPEED_HZ,
    .scl_wait_us = 0,
    .flags = {
      .disable_ack_check = 0
    }
  };

  err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_i2c_dev);
  if (err != ESP_OK) {
    if (s_owns_i2c_bus) {
      i2c_del_master_bus(s_i2c_bus);
      s_owns_i2c_bus = false;
    }
    s_i2c_bus = NULL;
    return err;
  }

  ESP_RETURN_ON_ERROR(pcm1864_select_page_zero(), PCM1864_TAG, "failed to select page 0");
  return ESP_OK;
}

esp_err_t pcm1864_deinit(void) {
  if (s_i2c_dev != NULL) {
    ESP_RETURN_ON_ERROR(i2c_master_bus_rm_device(s_i2c_dev), PCM1864_TAG, "failed to remove I2C device");
    s_i2c_dev = NULL;
  }

  if (s_owns_i2c_bus && s_i2c_bus != NULL) {
    ESP_RETURN_ON_ERROR(i2c_del_master_bus(s_i2c_bus), PCM1864_TAG, "failed to delete I2C bus");
  }

  s_i2c_bus = NULL;
  s_owns_i2c_bus = false;
  return ESP_OK;
}

esp_err_t pcm1864_configure_i2s_2ch_24in32_slave(void) {
  ESP_RETURN_ON_FALSE(s_i2c_dev != NULL, ESP_ERR_INVALID_STATE, PCM1864_TAG, "device not initialized");
  ESP_RETURN_ON_ERROR(pcm1864_select_page_zero(), PCM1864_TAG, "failed to select page 0");

  ESP_RETURN_ON_ERROR(pcm1864_apply_input_routing_and_gain(), PCM1864_TAG, "input routing/gain configuration failed");
  ESP_RETURN_ON_ERROR(pcm1864_force_clock_slave_mode(), PCM1864_TAG, "clock slave-mode configuration failed");
  ESP_RETURN_ON_ERROR(pcm1864_configure_processing_mode(true), PCM1864_TAG, "processing mode configuration failed");

  // Standard I2S format and output lane configuration.
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PCM_CFG, PCM1864_REG_0B_I2S_24IN32), PCM1864_TAG, "register 0x0B write failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_TDM_TX_SEL, PCM1864_REG_0C_STD_I2S), PCM1864_TAG, "register 0x0C write failed");
  ESP_RETURN_ON_ERROR(pcm1864_select_stereo_pair(PCM1864_STEREO_PAIR_VIN12), PCM1864_TAG, "stereo pair routing failed");
  ESP_RETURN_ON_ERROR(pcm1864_write_reg(PCM1864_REG_PWR_CTRL, PCM1864_PWR_CTRL_RUN), PCM1864_TAG, "register 0x70 write failed");

  return ESP_OK;
}

esp_err_t pcm1864_select_stereo_pair(pcm1864_stereo_pair_t pair) {
  ESP_RETURN_ON_FALSE(s_i2c_dev != NULL, ESP_ERR_INVALID_STATE, PCM1864_TAG, "device not initialized");
  ESP_RETURN_ON_ERROR(pcm1864_select_page_zero(), PCM1864_TAG, "failed to select page 0");

  switch (pair) {
    case PCM1864_STEREO_PAIR_VIN12:
      return pcm1864_set_serial_stereo_inputs(PCM1864_ADC1_INPUT_SEL_L_DEFAULT, PCM1864_ADC1_INPUT_SEL_R_DEFAULT);
    case PCM1864_STEREO_PAIR_VIN34:
      return pcm1864_set_serial_stereo_inputs(PCM1864_ADC2_INPUT_SEL_L_DEFAULT, PCM1864_ADC2_INPUT_SEL_R_DEFAULT);
    default:
      return ESP_ERR_INVALID_ARG;
  }
}

esp_err_t pcm1864_configure_tdm_4ch_24in32_master(void) {
  return pcm1864_configure_i2s_2ch_24in32_slave();
}
