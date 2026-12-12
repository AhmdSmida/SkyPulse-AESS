#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <freertos/semphr.h>

// ============================================================================
// SAMPLING, EXTERNAL SPI SRAM & BANDWIDTH CONFIGURATION
// ============================================================================
#define SERIAL_PREVIEW_CSV     1
#define SAMPLE_FREQ_HZ         20       // Optimal 20 Hz (configurable 1..50 Hz)
#define SAMPLE_PERIOD_MS       (1000 / SAMPLE_FREQ_HZ)

// External 16 MB SPI SRAM (IS66WVS16M8 / APS12804L):
// Holds 160,000 packed binary samples (16.32 MB) = 2h 13m @ 20 Hz!
#define EXT_SRAM_SIZE_BYTES    (16UL * 1024UL * 1024UL)
#define MAX_EXT_SAMPLES        160000UL

// Bandwidth-Adaptive Link Payload Ceiling (max bytes per single cloud TX):
// - In Normal Mode: sends all newly sampled rows immediately (no 20-row delay)
// - After Pass-Quiet: sends the ENTIRE pass in 1 message if <= this limit,
//   or splits into full-bandwidth chunks of this size if larger.
#define MAX_LINK_PAYLOAD_BYTES 16384UL
#define CSV_ROW_MAX_LEN        160

// Pass-Quiet Mode (supports up to 2 hours = 7200 seconds)
#define DEFAULT_PASS_SEC       30UL
#define MAX_PASS_SEC           7200UL   // 2-hour maximum satellite pass window
#define WDT_STALL_TIMEOUT_MS   4000UL

// ============================================================================
// MULTI-CHANNEL PIN MAP (ESP32-S3-DevKitC-1 — Zero Pin Collisions)
// ============================================================================
// Channel 1: I2C0 (BME280 Temp+Hum, 3x TMP117, INA3221)
static const int PIN_I2C0_SDA  = 8;
static const int PIN_I2C0_SCL  = 9;

// Channel 2: I2C1 (BMI088, LIS3DH)
static const int PIN_I2C1_SDA  = 17;
static const int PIN_I2C1_SCL  = 18;

// Channel 3: Acoustic (INMP441) + Fallback Power (1S LiFePO4 + BQ25185 UPS)
static const int PIN_MIC_SD    = 4;
static const int PIN_BATT_ADC  = 1;
static const int PIN_MAINS_OK  = 2;

// External Storage Bus: Hardware SPI (16 MB SPI SRAM)
static const int PIN_SRAM_CS   = 10;
static const int PIN_SRAM_MOSI = 11;
static const int PIN_SRAM_SCK  = 12;
static const int PIN_SRAM_MISO = 13;

// I2C Addresses
static const uint8_t ADDR_BME280   = 0x76;
static const uint8_t ADDR_TMP_LNA  = 0x48;
static const uint8_t ADDR_TMP_SDR  = 0x49;
static const uint8_t ADDR_TMP_PI   = 0x4A;
static const uint8_t ADDR_INA3221  = 0x40;
static const uint8_t ADDR_BMI_ACC  = 0x18;
static const uint8_t ADDR_BMI_GYRO = 0x68;
static const uint8_t ADDR_LIS3DH   = 0x19;

// ============================================================================
// PACKED BINARY SAMPLE RECORD (102 Bytes — Stored in External SPI SRAM)
// ============================================================================
typedef struct __attribute__((packed)) {
  uint32_t sample_id;
  uint32_t uptime_ms;
  uint8_t  mains_ok;
  float    batt_v;
  uint8_t  batt_soc;
  float    bme_t_c, bme_rh;
  float    tmp_lna_c, tmp_sdr_c, tmp_pi_c;
  float    bmi_ax, bmi_ay, bmi_az;
  float    bmi_gx, bmi_gy, bmi_gz;
  float    lis_ax, lis_ay, lis_az;
  float    ina_lna_v, ina_lna_ma;
  float    ina_pi_v,  ina_pi_ma;
  float    ina_fan_v, ina_fan_ma;
  float    mic_db_spl, mic_dbfs;
} SkyPulseSample_t;

// ============================================================================
// PARALLEL CHANNEL DATA & SYNC
// ============================================================================
typedef struct {
  float bme_t_c, bme_rh;
  float tmp_lna_c, tmp_sdr_c, tmp_pi_c;
  float ina_lna_v, ina_lna_ma;
  float ina_pi_v,  ina_pi_ma;
  float ina_fan_v, ina_fan_ma;
} Ch1_I2C0_Data_t;

typedef struct {
  float bmi_ax, bmi_ay, bmi_az;
  float bmi_gx, bmi_gy, bmi_gz;
  float lis_ax, lis_ay, lis_az;
} Ch2_I2C1_Data_t;

typedef struct {
  float mic_db_spl, mic_dbfs;
  bool mains_ok;
  float batt_v;
  uint8_t batt_soc;
} Ch3_AudioPwr_Data_t;

static Ch1_I2C0_Data_t     g_ch1Data = {};
static Ch2_I2C1_Data_t     g_ch2Data = {};
static Ch3_AudioPwr_Data_t g_ch3Data = {};

static EventGroupHandle_t xSyncGroup = nullptr;
static constexpr EventBits_t BIT_START_CH1  = (1 << 0);
static constexpr EventBits_t BIT_START_CH2  = (1 << 1);
static constexpr EventBits_t BIT_START_CH3  = (1 << 2);
static constexpr EventBits_t BIT_DONE_CH1   = (1 << 3);
static constexpr EventBits_t BIT_DONE_CH2   = (1 << 4);
static constexpr EventBits_t BIT_DONE_CH3   = (1 << 5);
static constexpr EventBits_t ALL_START_BITS = BIT_START_CH1 | BIT_START_CH2 | BIT_START_CH3;
static constexpr EventBits_t ALL_DONE_BITS  = BIT_DONE_CH1  | BIT_DONE_CH2  | BIT_DONE_CH3;

// ============================================================================
// EXTERNAL SPI SRAM RING CONTROLLER & PASS-QUIET STATE
// ============================================================================
typedef enum : uint8_t {
  COMMS_NORMAL = 0,       // Sends all newly sampled rows immediately
  COMMS_PASS_QUIET,       // RF silent during pass (up to 2h); logs to SPI SRAM
  COMMS_POST_PASS_DRAIN   // Restores link; sends full pass or bandwidth-max chunks
} CommsState_t;

static volatile CommsState_t g_commsState       = COMMS_NORMAL;
static volatile bool         g_passStartPending = false;
static volatile uint32_t     g_passDurationMs   = DEFAULT_PASS_SEC * 1000UL;
static uint32_t              g_passStartMs      = 0;

static uint32_t s_extHead  = 0;
static uint32_t s_extTail  = 0;
static uint32_t s_extCount = 0;

static SemaphoreHandle_t xSramMutex    = nullptr;
static TaskHandle_t      xTxTaskHandle = nullptr;
static volatile uint32_t g_hb_sample   = 0;
static volatile uint32_t g_hb_tx       = 0;

// Outbound payload buffer + Last-Message Backup buffer in internal DRAM
static char     s_txPayload[MAX_LINK_PAYLOAD_BYTES];
static char     s_backupPayload[MAX_LINK_PAYLOAD_BYTES];
static uint32_t s_backupMsgId    = 0;
static uint32_t s_backupRowCount = 0;
static size_t   s_backupLen      = 0;
static bool     g_hasBackup      = false;
static volatile bool g_resendLastRequested = false;

// ============================================================================
// HARDWARE SPI SRAM DRIVER (20 MHz)
// ============================================================================
static SPIClass s_sramSpi(FSPI);

static void ext_sram_write_bytes(uint32_t addr, const uint8_t *src, size_t len) {
  s_sramSpi.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SRAM_CS, LOW);
  s_sramSpi.transfer(0x02); // WRITE opcode
  s_sramSpi.transfer((addr >> 16) & 0xFF);
  s_sramSpi.transfer((addr >> 8)  & 0xFF);
  s_sramSpi.transfer(addr & 0xFF);
  for (size_t i = 0; i < len; i++) {
    s_sramSpi.transfer(src[i]);
  }
  digitalWrite(PIN_SRAM_CS, HIGH);
  s_sramSpi.endTransaction();
}

static void ext_sram_read_bytes(uint32_t addr, uint8_t *dst, size_t len) {
  s_sramSpi.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_SRAM_CS, LOW);
  s_sramSpi.transfer(0x03); // READ opcode
  s_sramSpi.transfer((addr >> 16) & 0xFF);
  s_sramSpi.transfer((addr >> 8)  & 0xFF);
  s_sramSpi.transfer(addr & 0xFF);
  for (size_t i = 0; i < len; i++) {
    dst[i] = s_sramSpi.transfer(0x00);
  }
  digitalWrite(PIN_SRAM_CS, HIGH);
  s_sramSpi.endTransaction();
}

static uint32_t ext_ring_push(const SkyPulseSample_t &sample) {
  uint32_t count = 0;
  if (xSemaphoreTake(xSramMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    uint32_t byte_addr = s_extHead * (uint32_t)sizeof(SkyPulseSample_t);
    ext_sram_write_bytes(byte_addr, (const uint8_t *)&sample, sizeof(SkyPulseSample_t));

    s_extHead = (s_extHead + 1UL) % MAX_EXT_SAMPLES;
    if (s_extCount == MAX_EXT_SAMPLES) {
      s_extTail = (s_extTail + 1UL) % MAX_EXT_SAMPLES; // Drop oldest if > 2h13m
    } else {
      s_extCount++;
    }
    count = s_extCount;
    xSemaphoreGive(xSramMutex);
  }
  return count;
}

static uint32_t ext_ring_count() {
  uint32_t count = 0;
  if (xSemaphoreTake(xSramMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    count = s_extCount;
    xSemaphoreGive(xSramMutex);
  }
  return count;
}

static bool ext_ring_peek(SkyPulseSample_t &out) {
  bool ok = false;
  if (xSemaphoreTake(xSramMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    if (s_extCount > 0) {
      uint32_t byte_addr = s_extTail * (uint32_t)sizeof(SkyPulseSample_t);
      ext_sram_read_bytes(byte_addr, (uint8_t *)&out, sizeof(SkyPulseSample_t));
      ok = true;
    }
    xSemaphoreGive(xSramMutex);
  }
  return ok;
}

static void ext_ring_advance_tail() {
  if (xSemaphoreTake(xSramMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
    if (s_extCount > 0) {
      s_extTail = (s_extTail + 1UL) % MAX_EXT_SAMPLES;
      s_extCount--;
    }
    xSemaphoreGive(xSramMutex);
  }
}

// ============================================================================
// MULTI-BUS I2C HELPERS
// ============================================================================
static uint16_t dig_T1 = 16384;
static int16_t  dig_T2 = 16384, dig_T3 = 0, dig_H2 = 256;

static bool i2c_write_reg(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t val) {
  bus.beginTransmission(addr);
  bus.write(reg);
  bus.write(val);
  return bus.endTransmission() == 0;
}

static bool i2c_read_bytes(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  bus.beginTransmission(addr);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) return false;
  if (bus.requestFrom((int)addr, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = bus.read();
  return true;
}

static uint16_t i2c_read_u16_be(TwoWire &bus, uint8_t addr, uint8_t reg) {
  uint8_t b[2] = {0, 0};
  if (!i2c_read_bytes(bus, addr, reg, b, 2)) return 0;
  return ((uint16_t)b[0] << 8) | b[1];
}

static uint8_t lifepo4_soc_pct(float v) {
  if (v >= 3.40f) return 100;
  if (v >= 3.32f) return (uint8_t)(80.0f + (v - 3.32f) * (20.0f / 0.08f));
  if (v >= 3.25f) return (uint8_t)(40.0f + (v - 3.25f) * (40.0f / 0.07f));
  if (v >= 3.10f) return (uint8_t)(15.0f + (v - 3.10f) * (25.0f / 0.15f));
  if (v >= 2.80f) return (uint8_t)((v - 2.80f) * (15.0f / 0.30f));
  return 0;
}

static void init_all_channels() {
  uint8_t cal[6] = {0};
  if (i2c_read_bytes(Wire, ADDR_BME280, 0x88, cal, 6)) {
    dig_T1 = (uint16_t)(cal[0] | (cal[1] << 8));
    dig_T2 = (int16_t)(cal[2] | (cal[3] << 8));
    dig_T3 = (int16_t)(cal[4] | (cal[5] << 8));
  }
  uint8_t h2b[2] = {0};
  if (i2c_read_bytes(Wire, ADDR_BME280, 0xE1, h2b, 2)) {
    dig_H2 = (int16_t)(h2b[0] | (h2b[1] << 8));
  }
  i2c_write_reg(Wire,  ADDR_BME280,   0xF2, 0x01); // Humidity 1x
  i2c_write_reg(Wire,  ADDR_BME280,   0xF4, 0x23); // Temp 1x, Pressure SKIPPED, Normal

  i2c_write_reg(Wire1, ADDR_BMI_ACC,  0x7D, 0x04);
  i2c_write_reg(Wire1, ADDR_BMI_ACC,  0x41, 0x01);
  i2c_write_reg(Wire1, ADDR_BMI_GYRO, 0x0F, 0x00);
  i2c_write_reg(Wire1, ADDR_LIS3DH,   0x20, 0x67); // 200 Hz ODR on LIS3DH
  i2c_write_reg(Wire1, ADDR_LIS3DH,   0x23, 0x88);
}

// ============================================================================
// STAGE 1: PARALLEL RAW SENSOR SAMPLING TASKS (Priority 4)
// ============================================================================
static void Task_Ch1_I2C0(void *pvParameters) {
  (void)pvParameters;
  for (;;) {
    xEventGroupWaitBits(xSyncGroup, BIT_START_CH1, pdTRUE, pdTRUE, portMAX_DELAY);

    Ch1_I2C0_Data_t d = {};
    uint8_t bme[5] = {0};
    if (i2c_read_bytes(Wire, ADDR_BME280, 0xFA, bme, 5)) {
      int32_t adc_t = ((int32_t)bme[0] << 12) | ((int32_t)bme[1] << 4) | (bme[2] >> 4);
      int32_t adc_h = ((int32_t)bme[3] << 8)  | bme[4];
      float t_fine  = ((adc_t / 16384.0f) - (dig_T1 / 1024.0f)) * (float)dig_T2;
      d.bme_t_c     = t_fine / 5120.0f;
      d.bme_rh      = adc_h * ((float)dig_H2 / 65536.0f);
    }

    d.tmp_lna_c  = ((int16_t)i2c_read_u16_be(Wire, ADDR_TMP_LNA, 0x00)) * 0.0078125f;
    d.tmp_sdr_c  = ((int16_t)i2c_read_u16_be(Wire, ADDR_TMP_SDR, 0x00)) * 0.0078125f;
    d.tmp_pi_c   = ((int16_t)i2c_read_u16_be(Wire, ADDR_TMP_PI,  0x00)) * 0.0078125f;

    d.ina_lna_ma = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x01)) >> 3) * 0.4f;
    d.ina_lna_v  = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x02)) >> 3) * 0.008f;
    d.ina_pi_ma  = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x03)) >> 3) * 0.4f;
    d.ina_pi_v   = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x04)) >> 3) * 0.008f;
    d.ina_fan_ma = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x05)) >> 3) * 0.4f;
    d.ina_fan_v  = (((int16_t)i2c_read_u16_be(Wire, ADDR_INA3221, 0x06)) >> 3) * 0.008f;

    g_ch1Data = d;
    xEventGroupSetBits(xSyncGroup, BIT_DONE_CH1);
  }
}

static void Task_Ch2_I2C1(void *pvParameters) {
  (void)pvParameters;
  for (;;) {
    xEventGroupWaitBits(xSyncGroup, BIT_START_CH2, pdTRUE, pdTRUE, portMAX_DELAY);

    Ch2_I2C1_Data_t d = {};
    uint8_t acc[6] = {0}, gyr[6] = {0}, lis[6] = {0};

    if (i2c_read_bytes(Wire1, ADDR_BMI_ACC, 0x12, acc, 6)) {
      d.bmi_ax = (int16_t)(acc[0] | (acc[1] << 8)) / 5460.0f;
      d.bmi_ay = (int16_t)(acc[2] | (acc[3] << 8)) / 5460.0f;
      d.bmi_az = (int16_t)(acc[4] | (acc[5] << 8)) / 5460.0f;
    }
    if (i2c_read_bytes(Wire1, ADDR_BMI_GYRO, 0x02, gyr, 6)) {
      d.bmi_gx = (int16_t)(gyr[0] | (gyr[1] << 8)) / 16.384f;
      d.bmi_gy = (int16_t)(gyr[2] | (gyr[3] << 8)) / 16.384f;
      d.bmi_gz = (int16_t)(gyr[4] | (gyr[5] << 8)) / 16.384f;
    }
    if (i2c_read_bytes(Wire1, ADDR_LIS3DH, 0x28 | 0x80, lis, 6)) {
      d.lis_ax = (((int16_t)(lis[0] | (lis[1] << 8))) >> 4) * 0.001f;
      d.lis_ay = (((int16_t)(lis[2] | (lis[3] << 8))) >> 4) * 0.001f;
      d.lis_az = (((int16_t)(lis[4] | (lis[5] << 8))) >> 4) * 0.001f;
    }

    g_ch2Data = d;
    xEventGroupSetBits(xSyncGroup, BIT_DONE_CH2);
  }
}

static void Task_Ch3_AudioPwr(void *pvParameters) {
  (void)pvParameters;
  for (;;) {
    xEventGroupWaitBits(xSyncGroup, BIT_START_CH3, pdTRUE, pdTRUE, portMAX_DELAY);

    Ch3_AudioPwr_Data_t d = {};
    uint32_t mic_mv  = analogReadMilliVolts(PIN_MIC_SD);
    d.mic_db_spl     = 30.0f + (mic_mv / 3300.0f) * 90.0f;
    d.mic_dbfs       = d.mic_db_spl - 120.0f;

    d.mains_ok       = (digitalRead(PIN_MAINS_OK) == HIGH);
    uint32_t batt_mv = analogReadMilliVolts(PIN_BATT_ADC);
    d.batt_v         = 2.50f + (batt_mv / 3300.0f) * 1.15f;
    d.batt_soc       = lifepo4_soc_pct(d.batt_v);

    g_ch3Data = d;
    xEventGroupSetBits(xSyncGroup, BIT_DONE_CH3);
  }
}

// ============================================================================
// STAGE 2: HIGH-RATE SAMPLING -> EXTERNAL SPI SRAM STORAGE (Priority 3)
// ============================================================================
static void Task_SampleToExtSram(void *pvParameters) {
  (void)pvParameters;
  TickType_t xLastWake = xTaskGetTickCount();
  const TickType_t xPeriod = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);
  uint32_t sample_id = 0;

  for (;;) {
    uint32_t ts_ms = millis();
    sample_id++;

    xEventGroupClearBits(xSyncGroup, ALL_DONE_BITS);
    xEventGroupSetBits(xSyncGroup, ALL_START_BITS);

    EventBits_t done = xEventGroupWaitBits(
      xSyncGroup, ALL_DONE_BITS, pdTRUE, pdTRUE, pdMS_TO_TICKS(40)
    );

    if ((done & ALL_DONE_BITS) == ALL_DONE_BITS) {
      SkyPulseSample_t s = {};
      s.sample_id  = sample_id;
      s.uptime_ms  = ts_ms;
      s.mains_ok   = g_ch3Data.mains_ok ? 1 : 0;
      s.batt_v     = g_ch3Data.batt_v;
      s.batt_soc   = g_ch3Data.batt_soc;
      s.bme_t_c    = g_ch1Data.bme_t_c;
      s.bme_rh     = g_ch1Data.bme_rh;
      s.tmp_lna_c  = g_ch1Data.tmp_lna_c;
      s.tmp_sdr_c  = g_ch1Data.tmp_sdr_c;
      s.tmp_pi_c   = g_ch1Data.tmp_pi_c;
      s.bmi_ax     = g_ch2Data.bmi_ax;
      s.bmi_ay     = g_ch2Data.bmi_ay;
      s.bmi_az     = g_ch2Data.bmi_az;
      s.bmi_gx     = g_ch2Data.bmi_gx;
      s.bmi_gy     = g_ch2Data.bmi_gy;
      s.bmi_gz     = g_ch2Data.bmi_gz;
      s.lis_ax     = g_ch2Data.lis_ax;
      s.lis_ay     = g_ch2Data.lis_ay;
      s.lis_az     = g_ch2Data.lis_az;
      s.ina_lna_v  = g_ch1Data.ina_lna_v;
      s.ina_lna_ma = g_ch1Data.ina_lna_ma;
      s.ina_pi_v   = g_ch1Data.ina_pi_v;
      s.ina_pi_ma  = g_ch1Data.ina_pi_ma;
      s.ina_fan_v  = g_ch1Data.ina_fan_v;
      s.ina_fan_ma = g_ch1Data.ina_fan_ma;
      s.mic_db_spl = g_ch3Data.mic_db_spl;
      s.mic_dbfs   = g_ch3Data.mic_dbfs;

      ext_ring_push(s);

      // In Normal Mode, notify TX task immediately (no 20-row batch delay)
      if (g_commsState == COMMS_NORMAL && xTxTaskHandle != nullptr) {
        xTaskNotifyGive(xTxTaskHandle);
      }
    }

    g_hb_sample = millis();
    vTaskDelayUntil(&xLastWake, xPeriod);
  }
}

// ============================================================================
// PASS-QUIET & BANDWIDTH-ADAPTIVE CSV FORMATTER / TRANSMITTER (Priority 2)
// ============================================================================
void trigger_pass_quiet(uint32_t duration_s) {
  if (duration_s == 0 || duration_s > MAX_PASS_SEC) {
    duration_s = MAX_PASS_SEC;
  }
  g_passDurationMs   = duration_s * 1000UL;
  g_passStartPending = true;
  if (xTxTaskHandle != nullptr) {
    xTaskNotifyGive(xTxTaskHandle);
  }
}

static void comms_enter_pass_quiet(uint32_t duration_s) {
  Serial.printf("{\"node_id\":\"skypulse_01\",\"status\":\"PASS_QUIET\",\"wake_in_s\":%lu}\n",
                (unsigned long)duration_s);
  Serial.flush();
  // Production Wi-Fi/RF shutdown:
  // mqttClient.disconnect(); WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
}

static void comms_exit_pass_quiet(uint32_t stored_samples) {
  // Production Wi-Fi/RF restore:
  // WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("\n{\"node_id\":\"skypulse_01\",\"status\":\"ONLINE\",\"stored_samples\":%lu}\n",
                (unsigned long)stored_samples);
}

static void poll_rx_commands() {
  static char cmdBuf[128];
  static size_t cmdLen = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        if ((cmdBuf[0] == 'R' || cmdBuf[0] == 'r') && cmdLen == 1) {
          g_resendLastRequested = true;
        } else if (cmdBuf[0] == 'P' || cmdBuf[0] == 'p') {
          uint32_t dur = DEFAULT_PASS_SEC;
          char *colon = strchr(cmdBuf, ':');
          if (colon != nullptr) {
            uint32_t parsed = (uint32_t)strtoul(colon + 1, nullptr, 10);
            if (parsed > 0) dur = parsed;
          }
          trigger_pass_quiet(dur);
        } else if (strstr(cmdBuf, "PASS_START") != nullptr) {
          uint32_t dur = DEFAULT_PASS_SEC;
          const char *key = strstr(cmdBuf, "duration_s");
          if (key != nullptr) {
            const char *val = strpbrk(key + 10, "0123456789");
            if (val != nullptr) {
              uint32_t parsed = (uint32_t)strtoul(val, nullptr, 10);
              if (parsed > 0) dur = parsed;
            }
          }
          trigger_pass_quiet(dur);
        }
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

static int format_sample_to_csv(const SkyPulseSample_t &s, char *dst, size_t maxLen) {
  return snprintf(
    dst, maxLen,
    "%lu,%lu,%u,%.2f,%u,"
    "%.2f,%.1f,%.2f,%.2f,%.2f,"
    "%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,"
    "%.2f,%.2f,%.2f,"
    "%.2f,%.1f,%.2f,%.1f,%.2f,%.1f,"
    "%.1f,%.1f\n",
    (unsigned long)s.sample_id, (unsigned long)s.uptime_ms,
    (unsigned)s.mains_ok, s.batt_v, (unsigned)s.batt_soc,
    s.bme_t_c, s.bme_rh, s.tmp_lna_c, s.tmp_sdr_c, s.tmp_pi_c,
    s.bmi_ax, s.bmi_ay, s.bmi_az, s.bmi_gx, s.bmi_gy, s.bmi_gz,
    s.lis_ax, s.lis_ay, s.lis_az,
    s.ina_lna_v, s.ina_lna_ma, s.ina_pi_v, s.ina_pi_ma, s.ina_fan_v, s.ina_fan_ma,
    s.mic_db_spl, s.mic_dbfs
  );
}

// Packs as many pending samples from External SPI SRAM as fit into MAX_LINK_PAYLOAD_BYTES
static uint32_t build_bandwidth_max_csv_payload(size_t &outBytes) {
  outBytes = 0;
  uint32_t rowsPacked = 0;
  SkyPulseSample_t s;
  char rowTmp[CSV_ROW_MAX_LEN];

  while (ext_ring_peek(s)) {
    int n = format_sample_to_csv(s, rowTmp, sizeof(rowTmp));
    if (n <= 0 || (size_t)n >= sizeof(rowTmp)) {
      ext_ring_advance_tail();
      continue;
    }
    // Stop before exceeding the link's maximum bandwidth/MTU payload budget
    if (outBytes + (size_t)n >= MAX_LINK_PAYLOAD_BYTES) {
      break;
    }
    memcpy(&s_txPayload[outBytes], rowTmp, (size_t)n);
    outBytes += (size_t)n;
    rowsPacked++;
    ext_ring_advance_tail();
  }
  s_txPayload[outBytes] = '\0';
  return rowsPacked;
}

static bool send_payload_to_database(const char *csvData, size_t len,
                                     uint32_t msgId, uint32_t rows, const char *tag) {
  if (g_commsState == COMMS_PASS_QUIET || len == 0) return false;

#if SERIAL_PREVIEW_CSV
  Serial.printf("\n[DB_TX %s] msg_id=%lu | rows=%lu | bytes=%u/%lu | backup_stored=%s\n",
                tag, (unsigned long)msgId, (unsigned long)rows,
                (unsigned)len, (unsigned long)MAX_LINK_PAYLOAD_BYTES,
                g_hasBackup ? "YES" : "NO");
  Serial.print(csvData);
#endif
  return true;
}

static void Task_SendToDatabase(void *pvParameters) {
  (void)pvParameters;
  uint32_t next_msg_id = 1;

#if SERIAL_PREVIEW_CSV
  Serial.println(
    "sample_id,uptime_ms,mains_ok,batt_v,batt_soc,"
    "bme_t_c,bme_rh,tmp_lna_c,tmp_sdr_c,tmp_pi_c,"
    "bmi_ax,bmi_ay,bmi_az,bmi_gx,bmi_gy,bmi_gz,"
    "lis_ax,lis_ay,lis_az,"
    "ina_lna_v,ina_lna_ma,ina_pi_v,ina_pi_ma,ina_fan_v,ina_fan_ma,"
    "mic_db_spl,mic_dbfs"
  );
#endif

  for (;;) {
    g_hb_tx = millis();
    poll_rx_commands();

    // 1. Transition into Pass-Quiet Mode (up to 2 hours)
    if (g_passStartPending && g_commsState != COMMS_PASS_QUIET) {
      g_passStartPending = false;
      comms_enter_pass_quiet(g_passDurationMs / 1000UL);
      g_passStartMs = millis();
      g_commsState  = COMMS_PASS_QUIET;
    }

    // 2. Stay RF-silent during Pass-Quiet while External SPI SRAM buffers samples
    if (g_commsState == COMMS_PASS_QUIET) {
      if ((millis() - g_passStartMs) >= g_passDurationMs) {
        uint32_t stored = ext_ring_count();
        g_commsState = (stored > 0) ? COMMS_POST_PASS_DRAIN : COMMS_NORMAL;
        comms_exit_pass_quiet(stored);
      } else {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
    }

    // 3. Resend last message backup if link drop was signaled ('R')
    if (g_resendLastRequested && g_hasBackup) {
      g_resendLastRequested = false;
      send_payload_to_database(s_backupPayload, s_backupLen,
                               s_backupMsgId, s_backupRowCount, "BACKUP_RESEND");
    }

    // 4. Post-Pass Drain: send entire pass in 1 shot if bandwidth allows,
    //    or split into maximum-bandwidth chunks until SPI SRAM is drained
    if (g_commsState == COMMS_POST_PASS_DRAIN) {
      uint32_t remainingBefore = ext_ring_count();
      if (remainingBefore > 0) {
        size_t payloadBytes = 0;
        uint32_t rowsSent = build_bandwidth_max_csv_payload(payloadBytes);
        uint32_t remainingAfter = ext_ring_count();

        if (rowsSent > 0) {
          uint32_t id = next_msg_id++;
          const char *tag = (remainingAfter == 0 && id > 0) ? "PASS_DRAIN_FULL_OR_FINAL"
                                                            : "PASS_DRAIN_MAX_BW_CHUNK";
          if (send_payload_to_database(s_txPayload, payloadBytes, id, rowsSent, tag)) {
            memcpy(s_backupPayload, s_txPayload, payloadBytes + 1);
            s_backupLen      = payloadBytes;
            s_backupMsgId    = id;
            s_backupRowCount = rowsSent;
            g_hasBackup      = true;
          }
        }
        vTaskDelay(pdMS_TO_TICKS(20)); // Minimal pacing to maximize throughput
        continue;
      } else {
        g_commsState = COMMS_NORMAL;
      }
    }

    // 5. Normal Mode: immediately send all newly sampled data (no 20-row wait)
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    if (g_commsState == COMMS_NORMAL && ext_ring_count() > 0) {
      size_t payloadBytes = 0;
      uint32_t rowsSent = build_bandwidth_max_csv_payload(payloadBytes);
      if (rowsSent > 0) {
        uint32_t id = next_msg_id++;
        if (send_payload_to_database(s_txPayload, payloadBytes, id, rowsSent, "LIVE_STREAM")) {
          memcpy(s_backupPayload, s_txPayload, payloadBytes + 1);
          s_backupLen      = payloadBytes;
          s_backupMsgId    = id;
          s_backupRowCount = rowsSent;
          g_hasBackup      = true;
        }
      }
    }
  }
}

// ============================================================================
// WATCHDOG SUPERVISOR TASK (Priority 5, Core 0 — Self-Monitoring)
// ============================================================================
static void Task_Watchdog(void *pvParameters) {
  (void)pvParameters;
  const TickType_t xCheckPeriod = pdMS_TO_TICKS(2000);

  for (;;) {
    uint32_t now = millis();
    bool sample_stalled = (now - g_hb_sample) > WDT_STALL_TIMEOUT_MS;
    bool tx_stalled     = (now - g_hb_tx)     > WDT_STALL_TIMEOUT_MS;

    if (sample_stalled || tx_stalled) {
      Serial.printf(
        "{\"event\":\"RTOS_WATCHDOG_FAULT\",\"sample_stall\":%s,\"tx_stall\":%s,\"uptime_ms\":%lu}\n",
        sample_stalled ? "true" : "false",
        tx_stalled ? "true" : "false",
        (unsigned long)now
      );
    }
    vTaskDelay(xCheckPeriod);
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(PIN_MAINS_OK, INPUT);

  // Init Hardware SPI for External 16 MB SPI SRAM
  pinMode(PIN_SRAM_CS, OUTPUT);
  digitalWrite(PIN_SRAM_CS, HIGH);
  s_sramSpi.begin(PIN_SRAM_SCK, PIN_SRAM_MISO, PIN_SRAM_MOSI, PIN_SRAM_CS);

  // Init Dual Independent I2C Buses
  Wire.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 400000);
  Wire.setTimeOut(50);

  Wire1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
  Wire1.setTimeOut(50);

  delay(150);
  init_all_channels();

  xSyncGroup = xEventGroupCreate();
  xSramMutex = xSemaphoreCreateMutex();

  uint32_t now = millis();
  g_hb_sample = now;
  g_hb_tx     = now;

  xTaskCreatePinnedToCore(Task_Watchdog,        "Watchdog",    2048, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(Task_Ch1_I2C0,        "Ch1_I2C0",    3072, nullptr, 4, nullptr, 1);
  xTaskCreatePinnedToCore(Task_Ch2_I2C1,        "Ch2_I2C1",    3072, nullptr, 4, nullptr, 0);
  xTaskCreatePinnedToCore(Task_Ch3_AudioPwr,    "Ch3_AudPwr",  2048, nullptr, 4, nullptr, 1);
  xTaskCreatePinnedToCore(Task_SampleToExtSram, "SampleSram",  4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(Task_SendToDatabase,  "SendDb",      4096, nullptr, 2, &xTxTaskHandle, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}