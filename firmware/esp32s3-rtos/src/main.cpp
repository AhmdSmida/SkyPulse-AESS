#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>

static const int PIN_I2C_SDA   = 8;
static const int PIN_I2C_SCL   = 9;
static const int PIN_MIC_SD    = 4;  // ADC1_CH3 (Wokwi proxy) / I2S_SD (real HW)
static const int PIN_MIC_SCK   = 5;  // I2S_SCK (real HW)
static const int PIN_MIC_WS    = 6;  // I2S_WS  (real HW)
static const int PIN_TMP_ALERT = 7;  // Wired-OR active-low TMP117 ALERT
static const int PIN_INA_CRI   = 10; // Active-low INA3221 Critical Alert
static const int PIN_INA_WAR   = 11; // Active-low INA3221 Warning Alert
static const int PIN_BMI_INT1  = 12; // Active-high BMI088 Accel INT1
static const int PIN_BMI_INT3  = 13; // Active-high BMI088 Gyro INT3
static const int PIN_LIS_INT1  = 14; // Active-high LIS3DH Shock INT1

static const uint8_t ADDR_BME280   = 0x76;
static const uint8_t ADDR_TMP_LNA  = 0x48;
static const uint8_t ADDR_TMP_SDR  = 0x49;
static const uint8_t ADDR_TMP_PI   = 0x4A;
static const uint8_t ADDR_BMI_ACC  = 0x18;
static const uint8_t ADDR_BMI_GYRO = 0x68;
static const uint8_t ADDR_LIS3DH   = 0x19;
static const uint8_t ADDR_INA3221  = 0x40;

typedef struct {
  uint32_t sample_id;
  uint32_t uptime_ms;
  float bme_t_c, bme_rh, bme_hpa;
  float tmp_lna_c, tmp_sdr_c, tmp_pi_c;
  float bmi_ax, bmi_ay, bmi_az;
  float bmi_gx, bmi_gy, bmi_gz;
  float lis_ax, lis_ay, lis_az;
  float ina_lna_ma, ina_lna_v;
  float ina_pi_ma,  ina_pi_v;
  float ina_fan_ma, ina_fan_v;
  float mic_db_spl, mic_dbfs;
  bool alert_tmp, alert_cri, alert_war, int_bmi_a, int_bmi_g, int_lis;
} SkyPulseFrame_t;

static QueueHandle_t xFrameQueue = nullptr;
static SemaphoreHandle_t xI2cMutex = nullptr;
static volatile uint32_t g_hb_sample = 0;

static uint16_t dig_T1 = 16384, dig_P1 = 32768;
static int16_t  dig_T2 = 16384, dig_T3 = 0, dig_H2 = 256;

static bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool i2c_read_bytes(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static uint16_t i2c_read_u16_be(uint8_t addr, uint8_t reg) {
  uint8_t b[2] = {0, 0};
  if (!i2c_read_bytes(addr, reg, b, 2)) return 0;
  return ((uint16_t)b[0] << 8) | b[1];
}

static void init_and_verify_sensors() {
  uint8_t id = 0;
  Serial.println("=== SkyPulse Hardware Identity Self-Test ===");

  i2c_read_bytes(ADDR_BME280, 0xD0, &id, 1);
  Serial.printf("BME280  @ 0x%02X -> ID=0x%02X (%s)\n", ADDR_BME280, id, (id == 0x60) ? "OK" : "ERR");
  uint8_t cal[8] = {0};
  if (i2c_read_bytes(ADDR_BME280, 0x88, cal, 8)) {
    dig_T1 = (uint16_t)(cal[0] | (cal[1] << 8));
    dig_T2 = (int16_t)(cal[2] | (cal[3] << 8));
    dig_T3 = (int16_t)(cal[4] | (cal[5] << 8));
    dig_P1 = (uint16_t)(cal[6] | (cal[7] << 8));
  }
  uint8_t h2b[2] = {0};
  if (i2c_read_bytes(ADDR_BME280, 0xE1, h2b, 2)) dig_H2 = (int16_t)(h2b[0] | (h2b[1] << 8));
  i2c_write_reg(ADDR_BME280, 0xF2, 0x01);
  i2c_write_reg(ADDR_BME280, 0xF4, 0x27);

  const uint8_t tmp_addrs[3] = { ADDR_TMP_LNA, ADDR_TMP_SDR, ADDR_TMP_PI };
  const char *tmp_names[3]   = { "TMP117_LNA", "TMP117_SDR", "TMP117_PI " };
  for (int i = 0; i < 3; i++) {
    uint16_t tid = i2c_read_u16_be(tmp_addrs[i], 0x0F);
    Serial.printf("%s @ 0x%02X -> ID=0x%04X (%s)\n", tmp_names[i], tmp_addrs[i], tid, (tid == 0x0117) ? "OK" : "ERR");
  }

  i2c_read_bytes(ADDR_BMI_ACC, 0x00, &id, 1);
  Serial.printf("BMI088A @ 0x%02X -> ID=0x%02X (%s)\n", ADDR_BMI_ACC, id, (id == 0x1E) ? "OK" : "ERR");
  i2c_write_reg(ADDR_BMI_ACC, 0x7D, 0x04);
  i2c_write_reg(ADDR_BMI_ACC, 0x41, 0x01);

  i2c_read_bytes(ADDR_BMI_GYRO, 0x00, &id, 1);
  Serial.printf("BMI088G @ 0x%02X -> ID=0x%02X (%s)\n", ADDR_BMI_GYRO, id, (id == 0x0F) ? "OK" : "ERR");
  i2c_write_reg(ADDR_BMI_GYRO, 0x0F, 0x00);

  i2c_read_bytes(ADDR_LIS3DH, 0x0F, &id, 1);
  Serial.printf("LIS3DH  @ 0x%02X -> ID=0x%02X (%s)\n", ADDR_LIS3DH, id, (id == 0x33) ? "OK" : "ERR");
  i2c_write_reg(ADDR_LIS3DH, 0x20, 0x57);
  i2c_write_reg(ADDR_LIS3DH, 0x23, 0x88);

  uint16_t mfr = i2c_read_u16_be(ADDR_INA3221, 0xFE);
  uint16_t die = i2c_read_u16_be(ADDR_INA3221, 0xFF);
  Serial.printf("INA3221 @ 0x%02X -> MFR=0x%04X DIE=0x%04X (%s)\n",
                ADDR_INA3221, mfr, die, (mfr == 0x5449 && die == 0x3220) ? "OK" : "ERR");
  Serial.printf("INMP441 @ GPIO%d (ADC1 proxy; real HW I2S SCK=%d WS=%d SD=%d)\n",
                PIN_MIC_SD, PIN_MIC_SCK, PIN_MIC_WS, PIN_MIC_SD);
  Serial.println("============================================");
}

static void Task_SampleSensors(void *pvParameters) {
  (void)pvParameters;
  TickType_t xLastWake = xTaskGetTickCount();
  const TickType_t xPeriod = pdMS_TO_TICKS(1000);
  uint32_t seq = 0;

  for (;;) {
    SkyPulseFrame_t f = {};
    f.sample_id = ++seq;
    f.uptime_ms = millis();

    if (xSemaphoreTake(xI2cMutex, pdMS_TO_TICKS(250)) == pdTRUE) {
      uint8_t bme[8] = {0};
      if (i2c_read_bytes(ADDR_BME280, 0xF7, bme, 8)) {
        int32_t adc_p = ((int32_t)bme[0] << 12) | ((int32_t)bme[1] << 4) | (bme[2] >> 4);
        int32_t adc_t = ((int32_t)bme[3] << 12) | ((int32_t)bme[4] << 4) | (bme[5] >> 4);
        int32_t adc_h = ((int32_t)bme[6] << 8)  | bme[7];
        float t_fine  = ((adc_t / 16384.0f) - (dig_T1 / 1024.0f)) * (float)dig_T2;
        f.bme_t_c     = t_fine / 5120.0f;
        f.bme_hpa     = ((1048576.0f - adc_p) * 6250.0f / (float)dig_P1) / 100.0f;
        f.bme_rh      = adc_h * ((float)dig_H2 / 65536.0f);
      }

      f.tmp_lna_c = ((int16_t)i2c_read_u16_be(ADDR_TMP_LNA, 0x00)) * 0.0078125f;
      f.tmp_sdr_c = ((int16_t)i2c_read_u16_be(ADDR_TMP_SDR, 0x00)) * 0.0078125f;
      f.tmp_pi_c  = ((int16_t)i2c_read_u16_be(ADDR_TMP_PI,  0x00)) * 0.0078125f;

      uint8_t acc[6] = {0}, gyr[6] = {0};
      if (i2c_read_bytes(ADDR_BMI_ACC, 0x12, acc, 6)) {
        f.bmi_ax = (int16_t)(acc[0] | (acc[1] << 8)) / 5460.0f;
        f.bmi_ay = (int16_t)(acc[2] | (acc[3] << 8)) / 5460.0f;
        f.bmi_az = (int16_t)(acc[4] | (acc[5] << 8)) / 5460.0f;
      }
      if (i2c_read_bytes(ADDR_BMI_GYRO, 0x02, gyr, 6)) {
        f.bmi_gx = (int16_t)(gyr[0] | (gyr[1] << 8)) / 16.384f;
        f.bmi_gy = (int16_t)(gyr[2] | (gyr[3] << 8)) / 16.384f;
        f.bmi_gz = (int16_t)(gyr[4] | (gyr[5] << 8)) / 16.384f;
      }

      uint8_t lis[6] = {0};
      if (i2c_read_bytes(ADDR_LIS3DH, 0x28 | 0x80, lis, 6)) {
        f.lis_ax = (((int16_t)(lis[0] | (lis[1] << 8))) >> 4) * 0.001f;
        f.lis_ay = (((int16_t)(lis[2] | (lis[3] << 8))) >> 4) * 0.001f;
        f.lis_az = (((int16_t)(lis[4] | (lis[5] << 8))) >> 4) * 0.001f;
      }

      f.ina_lna_ma = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x01)) >> 3) * 0.4f;
      f.ina_lna_v  = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x02)) >> 3) * 0.008f;
      f.ina_pi_ma  = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x03)) >> 3) * 0.4f;
      f.ina_pi_v   = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x04)) >> 3) * 0.008f;
      f.ina_fan_ma = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x05)) >> 3) * 0.4f;
      f.ina_fan_v  = (((int16_t)i2c_read_u16_be(ADDR_INA3221, 0x06)) >> 3) * 0.008f;

      xSemaphoreGive(xI2cMutex);
    }

    uint32_t mv = analogReadMilliVolts(PIN_MIC_SD);
    f.mic_db_spl = 30.0f + (mv / 3300.0f) * 90.0f;
    f.mic_dbfs   = f.mic_db_spl - 120.0f;

    f.alert_tmp = (digitalRead(PIN_TMP_ALERT) == LOW);
    f.alert_cri = (digitalRead(PIN_INA_CRI) == LOW);
    f.alert_war = (digitalRead(PIN_INA_WAR) == LOW);
    f.int_bmi_a = (digitalRead(PIN_BMI_INT1) == HIGH);
    f.int_bmi_g = (digitalRead(PIN_BMI_INT3) == HIGH);
    f.int_lis   = (digitalRead(PIN_LIS_INT1) == HIGH);

    g_hb_sample = millis();
    xQueueSend(xFrameQueue, &f, pdMS_TO_TICKS(50));
    vTaskDelayUntil(&xLastWake, xPeriod);
  }
}

#define LIVE_REFRESH_MODE 0
#define C_RST  "\033[0m"
#define C_BOLD "\033[1m"
#define C_RED  "\033[31m"
#define C_GRN  "\033[32m"
#define C_YLW  "\033[33m"
#define C_CYN  "\033[36m"

static void Task_TelemetryLog(void *pvParameters) {
  (void)pvParameters;
  SkyPulseFrame_t f;

  for (;;) {
    if (xQueueReceive(xFrameQueue, &f, pdMS_TO_TICKS(500)) == pdTRUE) {
      bool mic_alert = (f.mic_db_spl > 85.0f);
      bool any_fault = f.alert_tmp || f.alert_cri || f.alert_war ||
                       f.int_bmi_a || f.int_bmi_g || f.int_lis || mic_alert;

      float dt_lna = f.tmp_lna_c - f.bme_t_c;
      float dt_sdr = f.tmp_sdr_c - f.bme_t_c;
      float dt_pi  = f.tmp_pi_c  - f.bme_t_c;

      float p_lna_mw = f.ina_lna_v * f.ina_lna_ma;
      float p_pi_mw  = f.ina_pi_v  * f.ina_pi_ma;
      float p_fan_mw = f.ina_fan_v * f.ina_fan_ma;

      if (LIVE_REFRESH_MODE) Serial.print("\033[2J\033[H");

      Serial.printf(
        "\r\n" C_BOLD C_CYN
        "+----------------------------------------------------------------------+\r\n"
        "| SKYPULSE TELEMETRY | Sample #%-5lu | Uptime: %6.1f s | State: %s%-6s" C_CYN " |\r\n"
        "+----------------------------------------------------------------------+" C_RST "\r\n",
        (unsigned long)f.sample_id, f.uptime_ms / 1000.0f,
        any_fault ? C_RED : C_GRN, any_fault ? "ALERT" : "NORMAL"
      );

      Serial.printf("| " C_BOLD "ENV   (BME280 @0x76)" C_RST " | Box: %5.2f C | Hum: %5.1f %%RH | Press: %6.1f hPa |\r\n",
                    f.bme_t_c, f.bme_rh, f.bme_hpa);
      Serial.printf("| " C_BOLD "TEMP  (TMP117 x3)   " C_RST " | LNA: %5.2f C (%+4.1f) | SDR: %5.2f C (%+4.1f) | %s%s" C_RST " |\r\n"
                    "|                      | Pi : %5.2f C (%+4.1f) | ALERT(GPIO7): %s%-5s" C_RST "           |\r\n",
                    f.tmp_lna_c, dt_lna, f.tmp_sdr_c, dt_sdr, f.alert_tmp ? C_RED : C_GRN, f.alert_tmp ? "HOT!" : " OK ",
                    f.tmp_pi_c, dt_pi, f.alert_tmp ? C_RED : C_GRN, f.alert_tmp ? "LOW" : "HIGH");
      Serial.printf("| " C_BOLD "IMU   (BMI088)      " C_RST " | Acc(g): [%+5.2f, %+5.2f, %+5.2f] | INT1: %s%d" C_RST "        |\r\n"
                    "|                      | Gyr(d/s):[%+5.1f, %+5.1f, %+5.1f]| INT3: %s%d" C_RST "        |\r\n"
                    "| " C_BOLD "SHOCK (LIS3DH @0x19)" C_RST " | Acc(g): [%+5.2f, %+5.2f, %+5.2f] | INT1: %s%d" C_RST "        |\r\n",
                    f.bmi_ax, f.bmi_ay, f.bmi_az, f.int_bmi_a ? C_RED : C_GRN, f.int_bmi_a ? 1 : 0,
                    f.bmi_gx, f.bmi_gy, f.bmi_gz, f.int_bmi_g ? C_RED : C_GRN, f.int_bmi_g ? 1 : 0,
                    f.lis_ax, f.lis_ay, f.lis_az, f.int_lis   ? C_RED : C_GRN, f.int_lis   ? 1 : 0);
      Serial.printf("| " C_BOLD "PWR   (INA3221@0x40)" C_RST " | Ch1 LNA: %5.2f V | %6.1f mA | %6.0f mW | %s%-4s" C_RST " |\r\n"
                    "|                      | Ch2 Pi : %5.2f V | %6.1f mA | %6.0f mW | %s%-4s" C_RST " |\r\n"
                    "|                      | Ch3 Fan: %5.2f V | %6.1f mA | %6.0f mW | %s%-4s" C_RST " |\r\n",
                    f.ina_lna_v, f.ina_lna_ma, p_lna_mw, f.alert_cri ? C_RED : C_GRN, f.alert_cri ? "CRI!" : "OK",
                    f.ina_pi_v,  f.ina_pi_ma,  p_pi_mw,  f.alert_cri ? C_RED : C_GRN, f.alert_cri ? "CRI!" : "OK",
                    f.ina_fan_v, f.ina_fan_ma, p_fan_mw, f.alert_war ? C_YLW : C_GRN, f.alert_war ? "WAR!" : "OK");
      Serial.printf("| " C_BOLD "AUDIO (INMP441)     " C_RST " | Level: %5.1f dB SPL | %6.1f dBFS | Status: %s%-5s" C_RST " |\r\n"
                    "+----------------------------------------------------------------------+\r\n",
                    f.mic_db_spl, f.mic_dbfs,
                    mic_alert ? C_RED : (f.mic_db_spl > 70.0f ? C_YLW : C_GRN),
                    mic_alert ? "LOUD!" : (f.mic_db_spl > 70.0f ? "WARN" : "OK"));
    }
  }
}

static void Task_Watchdog(void *pvParameters) {
  (void)pvParameters;
  for (;;) {
    if ((millis() - g_hb_sample) > 4000) {
      Serial.println("{\"event\":\"RTOS_WATCHDOG_FAULT\",\"source\":\"Task_SampleSensors\"}");
    }
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(PIN_TMP_ALERT, INPUT_PULLUP);
  pinMode(PIN_INA_CRI,   INPUT_PULLUP);
  pinMode(PIN_INA_WAR,   INPUT_PULLUP);
  pinMode(PIN_BMI_INT1,  INPUT);
  pinMode(PIN_BMI_INT3,  INPUT);
  pinMode(PIN_LIS_INT1,  INPUT);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
  Wire.setTimeOut(50);
  delay(150);
  init_and_verify_sensors();

  xI2cMutex   = xSemaphoreCreateMutex();
  xFrameQueue = xQueueCreate(8, sizeof(SkyPulseFrame_t));
  g_hb_sample = millis();

  xTaskCreatePinnedToCore(Task_SampleSensors, "SampleSensors", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(Task_TelemetryLog,  "TelemetryLog",  4096, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(Task_Watchdog,      "Watchdog",      2048, nullptr, 4, nullptr, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
