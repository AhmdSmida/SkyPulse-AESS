#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#define FB_W 128
#define FB_H 68

typedef struct {
  pin_t pin_vin5v;
  pin_t pin_bat_pos;
  pin_t pin_chg_out;
  pin_t pin_vsense;
  pin_t pin_pg_ok;
  pin_t pin_sys3v3;
  buffer_t fb;
  uint32_t pixels[FB_W * FB_H];
} ups_state_t;

static inline uint32_t rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
  return ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)g << 8) | (uint32_t)r;
}

static void fill_rect(uint32_t *p, int x, int y, int w, int h, uint32_t c) {
  for (int j = y; j < y + h; j++) {
    if (j < 0 || j >= FB_H) continue;
    for (int i = x; i < x + w; i++) {
      if (i < 0 || i >= FB_W) continue;
      p[j * FB_W + i] = c;
    }
  }
}

static void render_ups_pcb(ups_state_t *s, bool mains_ok, bool charging, bool backup_active) {
  // Matte-black PCB substrate + white silkscreen border
  fill_rect(s->pixels, 0, 0, FB_W, FB_H, rgba(22, 24, 30, 255));
  fill_rect(s->pixels, 2, 2, FB_W - 4, 1, rgba(200, 205, 215, 255));
  fill_rect(s->pixels, 2, FB_H - 3, FB_W - 4, 1, rgba(200, 205, 215, 255));
  fill_rect(s->pixels, 2, 2, 1, FB_H - 4, rgba(200, 205, 215, 255));
  fill_rect(s->pixels, FB_W - 3, 2, 1, FB_H - 4, rgba(200, 205, 215, 255));

  // Gold header pads (left & right)
  for (int i = 0; i < 4; i++) {
    int py = 10 + i * 14;
    fill_rect(s->pixels, 5, py, 6, 6, rgba(218, 178, 68, 255));
    fill_rect(s->pixels, FB_W - 11, py, 6, 6, rgba(218, 178, 68, 255));
  }

  // Central BQ25185 QFN IC package + pin-1 marker
  fill_rect(s->pixels, 48, 14, 32, 24, rgba(48, 52, 60, 255));
  fill_rect(s->pixels, 50, 16, 28, 20, rgba(35, 38, 44, 255));
  fill_rect(s->pixels, 52, 18, 3, 3,   rgba(220, 220, 220, 255));

  // Power-path buck-boost inductor (L1) on left of IC
  fill_rect(s->pixels, 22, 18, 16, 16, rgba(72, 76, 86, 255));
  fill_rect(s->pixels, 24, 20, 12, 12, rgba(56, 60, 68, 255));

  // 3 Live Status LEDs along bottom edge:
  //   Left:   GREEN  = Mains 5V OK
  //   Middle: BLUE   = Charging LiFePO4
  //   Right:  RED    = Backup UPS Active
  fill_rect(s->pixels, 28, 48, 12, 10, mains_ok      ? rgba(40, 235, 95, 255)  : rgba(25, 60, 35, 255));
  fill_rect(s->pixels, 58, 48, 12, 10, charging      ? rgba(0, 195, 255, 255)  : rgba(20, 45, 65, 255));
  fill_rect(s->pixels, 88, 48, 12, 10, backup_active ? rgba(245, 55, 55, 255)  : rgba(65, 24, 24, 255));

  buffer_write(s->fb, 0, s->pixels, sizeof(s->pixels));
}

static void on_update_250ms(void *user_data) {
  ups_state_t *s = (ups_state_t *)user_data;

  bool mains_ok = (pin_read(s->pin_vin5v) == HIGH);
  float batt_v  = pin_adc_read(s->pin_bat_pos);
  if (batt_v < 2.50f) batt_v = 2.80f;

  // Enable charging when mains is present and cell is below 3.55V float
  bool charging      = mains_ok && (batt_v < 3.55f);
  bool backup_active = !mains_ok && (batt_v >= 2.80f);

  pin_write(s->pin_chg_out, mains_ok ? HIGH : LOW);
  pin_write(s->pin_pg_ok,   mains_ok ? HIGH : LOW);
  pin_write(s->pin_sys3v3,  (mains_ok || backup_active) ? HIGH : LOW);

  // Scale 2.50V..3.65V -> 0.00V..3.30V for ESP32-S3 ADC1 (matches main.cpp)
  float v_adc = ((batt_v - 2.50f) / 1.15f) * 3.30f;
  if (v_adc < 0.0f) v_adc = 0.0f;
  if (v_adc > 3.30f) v_adc = 3.30f;
  pin_dac_write(s->pin_vsense, v_adc);

  render_ups_pcb(s, mains_ok, charging, backup_active);
}

void chip_init(void) {
  ups_state_t *s = (ups_state_t *)calloc(1, sizeof(ups_state_t));

  pin_init("GND", INPUT);
  s->pin_vin5v   = pin_init("VIN5V",  INPUT);
  s->pin_bat_pos = pin_init("BAT+",   ANALOG);
  s->pin_chg_out = pin_init("CHG",    OUTPUT);
  s->pin_vsense  = pin_init("VSENSE", ANALOG);
  s->pin_pg_ok   = pin_init("PG_OK",  OUTPUT);
  s->pin_sys3v3  = pin_init("SYS3V3", OUTPUT);

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);

  on_update_250ms(s);

  const timer_config_t t_cfg = { .callback = on_update_250ms, .user_data = s };
  timer_t t = timer_init(&t_cfg);
  timer_start(t, 250000, true); // 4 Hz update
}