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

#ifndef PCM1864_H_
#define PCM1864_H_

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  PCM1864_STEREO_PAIR_VIN12 = 0,
  PCM1864_STEREO_PAIR_VIN34 = 1,
} pcm1864_stereo_pair_t;

// Create/control the PCM1864 I2C interface.
esp_err_t pcm1864_init(void);
esp_err_t pcm1864_deinit(void);

// Configure PCM1864 for 2-channel standard I2S, 24-bit audio in 32-bit slots, bus slave.
esp_err_t pcm1864_configure_i2s_2ch_24in32_slave(void);

// Re-route the stereo serial output between the VIN1/VIN2 and VIN3/VIN4 analog pairs.
esp_err_t pcm1864_select_stereo_pair(pcm1864_stereo_pair_t pair);

// Backward-compatible alias used by older integration code.
esp_err_t pcm1864_configure_tdm_4ch_24in32_master(void);

// Read a PCM1864 page-0 register.
esp_err_t pcm1864_read_reg(uint8_t reg_addr, uint8_t *value);

#ifdef __cplusplus
}
#endif

#endif // PCM1864_H_
