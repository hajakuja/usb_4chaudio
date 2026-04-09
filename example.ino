#include <Arduino.h>
#include <Wire.h>
#include <driver/i2s.h>

// =========== EDIT PINS (ESP32-S3 GPIO numbers) ===========
static const int PIN_I2C_SDA = 8;
static const int PIN_I2C_SCL = 9;
static const int PIN_I2S_BCLK = 17;
static const int PIN_I2S_LRCK = 16;
static const int PIN_I2S_DIN  = 15;
// =========================================================

#define PCM1864_ADDR 0x4A        // change to 0x4B if AD pin is high
static const int SAMPLE_RATE = 48000;

// PCM1864 Page 0 registers
#define REG_PAGE_SELECT 0x00
#define REG_IFACE       0x0B
#define REG_SEL_L       0x06
#define REG_SEL_R       0x07
#define REG_PGA_CH1_L   0x01
#define REG_PGA_CH1_R   0x02
#define REG_CLKCFG      0x20
#define REG_PLLCFG      0x28

// Helpful status regs (for logging)
#define REG_STAT_0      0x72
#define REG_STAT_1      0x73
#define REG_STAT_2      0x74
#define REG_STAT_3      0x75
#define REG_STAT_4      0x78

// ==== Input select encodings ====
// Bit6=1 for single-ended; SEL field picks VIN#.
// SE Left/Right (VIN1..VIN4):
#define SEL_SE_VIN1   0x41
#define SEL_SE_VIN2   0x42
#define SEL_SE_VIN3   0x44
#define SEL_SE_VIN4   0x48
// Differential (generic):
#define SEL_DIFF      0x50   // route ADC to differential VIN pair

// Mic gain (combined analog/digital). 0x00 ≈ 0 dB. 0x38 ≈ +28 dB.
static const uint8_t GAIN_L = 0x38;
static const uint8_t GAIN_R = 0x38;

// I2C helpers
static bool i2cWrite(uint8_t reg, uint8_t val){
  Wire.beginTransmission(PCM1864_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool i2cRead(uint8_t reg, uint8_t &val){
  Wire.beginTransmission(PCM1864_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)PCM1864_ADDR, 1) != 1) return false;
  val = Wire.read();
  return true;
}

static void dumpStatus() {
  uint8_t v72,v73,v74,v75,v78;
  if (i2cRead(REG_STAT_0, v72) &&
      i2cRead(REG_STAT_1, v73) &&
      i2cRead(REG_STAT_2, v74) &&
      i2cRead(REG_STAT_3, v75) &&
      i2cRead(REG_STAT_4, v78)) {
    Serial.printf("STAT: 0x72=0x%02X FS=0x%02X 0x74=0x%02X 0x75=0x%02X 0x78=0x%02X\n",
      v72, v73, v74, v75, v78);
  }
}

// I2S init (master RX, 48 kHz, 32-bit slots, stereo)
static void i2s_init_rx(){
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_I2S;
  cfg.intr_alloc_flags = 0;
  cfg.dma_buf_count = 6;
  cfg.dma_buf_len = 256;
  cfg.use_apll = true;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0; // no MCLK

  i2s_pin_config_t pins = {};
  pins.bck_io_num = PIN_I2S_BCLK;
  pins.ws_io_num = PIN_I2S_LRCK;
  pins.data_in_num = PIN_I2S_DIN;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.mck_io_num = I2S_PIN_NO_CHANGE;

  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pins);
  i2s_zero_dma_buffer(I2S_NUM_0);
}

// Apply an input mapping + gains
static void set_input(uint8_t selL, uint8_t selR){
  i2cWrite(REG_PAGE_SELECT, 0x00);
  i2cWrite(REG_SEL_L, selL);
  i2cWrite(REG_SEL_R, selR);
  i2cWrite(REG_PGA_CH1_L, (selL ? GAIN_L : 0x00)); // mute gain if muted
  i2cWrite(REG_PGA_CH1_R, (selR ? GAIN_R : 0x00));
}

// Measure RMS of both channels over a short window
static void measure_rms_both(float &rmsL, float &rmsR, int ms=140){
  // flush once
  uint32_t tmp[256];
  size_t got = 0;
  i2s_read(I2S_NUM_0, tmp, sizeof(tmp), &got, pdMS_TO_TICKS(20));

  const uint32_t tEnd = millis() + ms;
  long double accL = 0, accR = 0;
  size_t countL = 0, countR = 0;

  while (millis() < tEnd) {
    size_t nbytes = 0;
    if (i2s_read(I2S_NUM_0, tmp, sizeof(tmp), &nbytes, pdMS_TO_TICKS(20)) == ESP_OK && nbytes){
      size_t frames = nbytes / (4*2);
      for (size_t i=0;i<frames;i++){
        int32_t sL = (int32_t)tmp[2*i + 0];
        int32_t sR = (int32_t)tmp[2*i + 1];
        accL += (long double)sL * (long double)sL;
        accR += (long double)sR * (long double)sR;
        countL++; countR++;
      }
    }
  }
  rmsL = (countL ? sqrt((double)(accL / (long double)countL)) / (float)INT32_MAX : 0.0f);
  rmsR = (countR ? sqrt((double)(accR / (long double)countR)) / (float)INT32_MAX : 0.0f);
}

// Auto-probe candidates (now used for scanning/printing)
struct Candidate {
  const char* label;
  uint8_t selL;
  uint8_t selR;
};
static const Candidate candidates[] = {
  // Single-ended VIN1..VIN4 on Left
  {"SE VIN1 → L", SEL_SE_VIN1, 0x00},
  {"SE VIN2 → L", SEL_SE_VIN2, 0x00},
  {"SE VIN3 → L", SEL_SE_VIN3, 0x00},
  {"SE VIN4 → L", SEL_SE_VIN4, 0x00},
  // Single-ended on Right (in case mic wired to R path)
  {"SE VIN1 → R", 0x00, SEL_SE_VIN1},
  {"SE VIN2 → R", 0x00, SEL_SE_VIN2},
  {"SE VIN3 → R", 0x00, SEL_SE_VIN3},
  {"SE VIN4 → R", 0x00, SEL_SE_VIN4},
  // Differential common cases (Left and Right)
  {"DIFF VINx → L", SEL_DIFF, 0x00},
  {"DIFF VINx → R", 0x00, SEL_DIFF},
};

static void scan_all_inputs(){
  Serial.println("---- Mic scan ----");
  for (const auto &c : candidates){
    set_input(c.selL, c.selR);
    vTaskDelay(pdMS_TO_TICKS(30));  // settle routing/gains
    float rmsL=0, rmsR=0;
    measure_rms_both(rmsL, rmsR, 160);
    Serial.printf("%-13s | RMS L=%.5f  RMS R=%.5f\n", c.label, rmsL, rmsR);
  }
  dumpStatus();
  Serial.println("------------------");
}

void setup(){
  Serial.begin(115200);
  delay(150);

  // I2C and a couple sanity logs
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  i2cWrite(REG_PAGE_SELECT, 0x00);
  uint8_t v;
  if (i2cRead(REG_IFACE, v)) Serial.printf("IFACE(0x0B)=0x%02X\n", v);
  if (i2cRead(REG_CLKCFG, v)) Serial.printf("CLKCFG(0x20)=0x%02X\n", v);
  if (i2cRead(REG_PLLCFG, v)) Serial.printf("PLLCFG(0x28)=0x%02X\n", v);

  // I2S clocks (master)
  i2s_init_rx();

  Serial.println("Init done. Scanning all microphone routes...");
}

void loop(){
  static uint32_t lastScan = 0;
  if (millis() - lastScan > 1000) {   // scan about once per second
    lastScan = millis();
    scan_all_inputs();
  }

  // (Optional) you could also keep a continuous peak display on whatever
  // mapping you like here, but scanning already prints live RMS snapshots.
}