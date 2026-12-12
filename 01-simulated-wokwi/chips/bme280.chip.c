#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define FB_W 96
#define FB_H 112

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_csb;
  pin_t pin_sdo;
  uint32_t attr_temp;
  uint32_t attr_hum;
  uint32_t attr_press;
  uint8_t reg;
  uint8_t ctrl_hum;
  uint8_t ctrl_meas;
  uint8_t config;
  uint8_t data_latch[8];
  bool expect_reg;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} bme280_t;

static inline void fill_rect(rgba_t *px, int x0, int y0, int w, int h, rgba_t c) {
  for (int y = y0; y < y0 + h; y++) {
    if (y < 0 || y >= FB_H) continue;
    for (int x = x0; x < x0 + w; x++) {
      if (x < 0 || x >= FB_W) continue;
      px[y * FB_W + x] = c;
    }
  }
}

static inline void fill_circle(rgba_t *px, int cx, int cy, int r, rgba_t c) {
  for (int y = cy - r; y <= cy + r; y++) {
    if (y < 0 || y >= FB_H) continue;
    for (int x = cx - r; x <= cx + r; x++) {
      if (x < 0 || x >= FB_W) continue;
      int dx = x - cx, dy = y - cy;
      if (dx * dx + dy * dy <= r * r) px[y * FB_W + x] = c;
    }
  }
}

static void latch_sensor_data(bme280_t *s) {
  float t = attr_read_float(s->attr_temp);
  float h = attr_read_float(s->attr_hum);
  float p = attr_read_float(s->attr_press);

  int32_t adc_t = 262144 + (int32_t)lroundf(t * 5120.0f);
  if (adc_t < 0) adc_t = 0;
  if (adc_t > 1048575) adc_t = 1048575;

  int32_t adc_p = 1048576 - (int32_t)lroundf((p * 100.0f) * 32768.0f / 6250.0f);
  if (adc_p < 0) adc_p = 0;
  if (adc_p > 1048575) adc_p = 1048575;

  int32_t adc_h = (int32_t)lroundf(h * 256.0f);
  if (adc_h < 0) adc_h = 0;
  if (adc_h > 65535) adc_h = 65535;

  s->data_latch[0] = (uint8_t)((adc_p >> 12) & 0xFF);
  s->data_latch[1] = (uint8_t)((adc_p >> 4) & 0xFF);
  s->data_latch[2] = (uint8_t)((adc_p << 4) & 0xF0);
  s->data_latch[3] = (uint8_t)((adc_t >> 12) & 0xFF);
  s->data_latch[4] = (uint8_t)((adc_t >> 4) & 0xFF);
  s->data_latch[5] = (uint8_t)((adc_t << 4) & 0xF0);
  s->data_latch[6] = (uint8_t)((adc_h >> 8) & 0xFF);
  s->data_latch[7] = (uint8_t)(adc_h & 0xFF);
}

static void render_bme280(bme280_t *s) {
  const rgba_t pcb    = { 0x4E, 0x1E, 0x7A, 0xFF };
  const rgba_t border = { 0x35, 0x12, 0x56, 0xFF };
  const rgba_t gold   = { 0xD8, 0xB2, 0x4C, 0xFF };
  const rgba_t hole   = { 0x1A, 0x1A, 0x1E, 0xFF };
  const rgba_t silver = { 0xC8, 0xCE, 0xD4, 0xFF };
  const rgba_t rim    = { 0x8A, 0x92, 0x9A, 0xFF };
  const rgba_t smd    = { 0x22, 0x24, 0x2A, 0xFF };
  const rgba_t track  = { 0x26, 0x10, 0x3E, 0xFF };
  const rgba_t white  = { 0xEC, 0xEE, 0xF2, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, border);
  fill_rect(s->px, 2, 2, FB_W - 4, FB_H - 4, pcb);
  fill_circle(s->px, 78, 16, 8, gold);
  fill_circle(s->px, 78, 16, 4, hole);
  fill_rect(s->px, 14, 10, 48, 2, white);
  for (int i = 0; i < 6; i++) fill_circle(s->px, 6, 12 + i * 17, 3, gold);
  fill_rect(s->px, 34, 24, 30, 30, rim);
  fill_rect(s->px, 36, 26, 26, 26, silver);
  fill_circle(s->px, 55, 34, 2, hole);
  fill_rect(s->px, 20, 30, 8, 5, gold); fill_rect(s->px, 22, 30, 4, 5, smd);
  fill_rect(s->px, 20, 42, 8, 5, gold); fill_rect(s->px, 22, 42, 4, 5, smd);
  fill_rect(s->px, 70, 38, 12, 6, gold); fill_rect(s->px, 73, 38, 6, 6, smd);

  float t = attr_read_float(s->attr_temp);
  float h = attr_read_float(s->attr_hum);
  float p = attr_read_float(s->attr_press);

  int wt = (int)((t + 40.0f) / 125.0f * 72.0f);
  int wh = (int)(h / 100.0f * 72.0f);
  int wp = (int)((p - 300.0f) / 800.0f * 72.0f);
  if (wt < 2) wt = 2; if (wt > 72) wt = 72;
  if (wh < 2) wh = 2; if (wh > 72) wh = 72;
  if (wp < 2) wp = 2; if (wp > 72) wp = 72;

  rgba_t c_t = (t > 50.0f) ? (rgba_t){0xEE, 0x44, 0x33, 0xFF} : (rgba_t){0xFA, 0x90, 0x3E, 0xFF};
  rgba_t c_h = (h > 85.0f) ? (rgba_t){0xEE, 0x44, 0x33, 0xFF} : (rgba_t){0x12, 0xB5, 0xCB, 0xFF};
  rgba_t c_p = {0x81, 0xC9, 0x95, 0xFF};

  fill_rect(s->px, 16, 68, 72, 8, track); fill_rect(s->px, 16, 68, wt, 8, c_t);
  fill_rect(s->px, 16, 82, 72, 8, track); fill_rect(s->px, 16, 82, wh, 8, c_h);
  fill_rect(s->px, 16, 96, 72, 8, track); fill_rect(s->px, 16, 96, wp, 8, c_p);

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static bool on_connect(void *ud, uint32_t addr, bool read) {
  bme280_t *s = (bme280_t *)ud;
  if (pin_read(s->pin_csb) == LOW) return false;
  uint32_t my_addr = (pin_read(s->pin_sdo) == HIGH) ? 0x77 : 0x76;
  if (addr != my_addr) return false;
  if (!read) s->expect_reg = true;
  else if (s->reg >= 0xF7 && s->reg <= 0xFE) latch_sensor_data(s);
  return true;
}

static bool on_write(void *ud, uint8_t data) {
  bme280_t *s = (bme280_t *)ud;
  if (s->expect_reg) { s->reg = data; s->expect_reg = false; }
  else {
    if (s->reg == 0xF2) s->ctrl_hum = data;
    else if (s->reg == 0xF4) s->ctrl_meas = data;
    else if (s->reg == 0xF5) s->config = data;
    s->reg++;
  }
  return true;
}

static uint8_t on_read(void *ud) {
  bme280_t *s = (bme280_t *)ud;
  uint8_t r = s->reg++;
  if (r == 0xD0) return 0x60;
  if (r == 0xF2) return s->ctrl_hum;
  if (r == 0xF3) return 0x00;
  if (r == 0xF4) return s->ctrl_meas;
  if (r == 0xF5) return s->config;
  if (r >= 0xF7 && r <= 0xFE) return s->data_latch[r - 0xF7];
  switch (r) {
    case 0x88: return 0x00; case 0x89: return 0x40;
    case 0x8A: return 0x00; case 0x8B: return 0x40;
    case 0x8E: return 0x00; case 0x8F: return 0x80;
    case 0xE1: return 0x00; case 0xE2: return 0x01;
    default: return 0x00;
  }
}

static void on_timer(void *ud) { render_bme280((bme280_t *)ud); }

void chip_init(void) {
  bme280_t *s = (bme280_t *)calloc(1, sizeof(bme280_t));
  s->pin_csb = pin_init("CSB", INPUT_PULLUP);
  s->pin_sdo = pin_init("SDO", INPUT_PULLDOWN);
  s->attr_temp  = attr_init_float("temperature", 28.5f);
  s->attr_hum   = attr_init_float("humidity", 52.0f);
  s->attr_press = attr_init_float("pressure", 1013.0f);

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  render_bme280(s);

  const i2c_config_t i2c_cfg = {
    .address = 0, .scl = pin_init("SCL", INPUT_PULLUP), .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_connect, .read = on_read, .write = on_write, .user_data = s
  };
  i2c_init(&i2c_cfg);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 120000, true);
}
