#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 120
#define FB_H 56

static const float CAPACITY_MAS   = 6000.0f * 3600.0f;
static const float CHARGE_CURR_MA = 1000.0f;

typedef struct {
  pin_t pin_chg;
  pin_t pin_bpos;
  uint32_t attr_soc;
  uint32_t attr_load_ma;
  uint32_t attr_time_scale;
  float soc;
  float last_soc_slider;
  buffer_t fb;
  uint32_t pixels[FB_W * FB_H];
} lifepo4_state_t;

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

static void render_battery(lifepo4_state_t *s, bool charging) {
  // Background
  fill_rect(s->pixels, 0, 0, FB_W, FB_H, rgba(24, 28, 36, 255));

  // Negative metallic cap (left)
  fill_rect(s->pixels, 4, 8, 6, 40, rgba(165, 175, 185, 255));
  fill_rect(s->pixels, 4, 8, 6, 6,  rgba(215, 225, 235, 255));

  // Cylindrical 32700 blue wrap body
  fill_rect(s->pixels, 10, 6, 94, 44, rgba(22, 105, 185, 255));
  fill_rect(s->pixels, 10, 6, 94, 8,  rgba(55, 145, 225, 255)); // top highlight
  fill_rect(s->pixels, 10, 44, 94, 6, rgba(14, 70, 130, 255));  // bottom shadow

  // Positive silver button terminal (right)
  fill_rect(s->pixels, 104, 8, 4, 40, rgba(190, 200, 210, 255));
  fill_rect(s->pixels, 108, 17, 8, 22, rgba(210, 220, 230, 255));
  fill_rect(s->pixels, 108, 17, 8, 5,  rgba(245, 250, 255, 255));

  // Minus (-) and Plus (+) markings
  fill_rect(s->pixels, 15, 27, 8, 2, rgba(240, 248, 255, 255));
  fill_rect(s->pixels, 90, 27, 8, 2, rgba(240, 248, 255, 255));
  fill_rect(s->pixels, 93, 24, 2, 8, rgba(240, 248, 255, 255));

  // Live SoC gauge bar inside cell
  fill_rect(s->pixels, 28, 19, 56, 18, rgba(12, 34, 60, 255));
  int bar_w = (int)((s->soc / 100.0f) * 52.0f);
  if (bar_w < 0) bar_w = 0;
  if (bar_w > 52) bar_w = 52;

  uint32_t bar_col = (s->soc > 40.0f) ? rgba(46, 213, 115, 255) :
                     (s->soc > 15.0f) ? rgba(255, 190, 36, 255) :
                                        rgba(235, 64, 52, 255);
  fill_rect(s->pixels, 30, 21, bar_w, 14, bar_col);

  // Cyan charging indicator dot at top-right of wrap
  if (charging) {
    fill_rect(s->pixels, 92, 10, 6, 6, rgba(0, 235, 255, 255));
  }

  buffer_write(s->fb, 0, s->pixels, sizeof(s->pixels));
}

static float soc_to_voltage(float soc, bool charging) {
  float v;
  if (soc >= 100.0f)      v = charging ? 3.55f : 3.40f;
  else if (soc >= 80.0f)  v = 3.32f + (soc - 80.0f) * (0.08f / 20.0f);
  else if (soc >= 40.0f)  v = 3.25f + (soc - 40.0f) * (0.07f / 40.0f);
  else if (soc >= 15.0f)  v = 3.10f + (soc - 15.0f) * (0.15f / 25.0f);
  else if (soc > 0.0f)    v = 2.80f + soc * (0.30f / 15.0f);
  else                    v = 2.80f;

  if (charging && soc < 100.0f) {
    v += 0.12f;
    if (v > 3.60f) v = 3.60f;
  }
  return v;
}

static void on_tick_1s(void *user_data) {
  lifepo4_state_t *s = (lifepo4_state_t *)user_data;

  float slider_soc = attr_read_float(s->attr_soc);
  if (fabsf(slider_soc - s->last_soc_slider) > 0.5f) {
    s->soc = slider_soc;
    s->last_soc_slider = slider_soc;
  }

  bool charging = (pin_read(s->pin_chg) == HIGH);
  float load_ma = attr_read_float(s->attr_load_ma);
  float speed   = attr_read_float(s->attr_time_scale);
  if (speed < 1.0f) speed = 1.0f;

  if (charging) {
    if (s->soc < 100.0f) {
      s->soc += ((CHARGE_CURR_MA * speed) / CAPACITY_MAS) * 100.0f;
      if (s->soc > 100.0f) s->soc = 100.0f;
    }
  } else {
    if (s->soc > 0.0f) {
      s->soc -= ((load_ma * speed) / CAPACITY_MAS) * 100.0f;
      if (s->soc < 0.0f) s->soc = 0.0f;
    }
  }

  // Output real LiFePO4 terminal voltage (2.80V - 3.60V) to the UPS card
  pin_dac_write(s->pin_bpos, soc_to_voltage(s->soc, charging));
  render_battery(s, charging);
}

void chip_init(void) {
  lifepo4_state_t *s = (lifepo4_state_t *)calloc(1, sizeof(lifepo4_state_t));
  pin_init("B-", INPUT);
  s->pin_chg  = pin_init("CHG", INPUT);
  s->pin_bpos = pin_init("B+", ANALOG);

  s->attr_soc        = attr_init_float("soc", 100.0f);
  s->attr_load_ma    = attr_init_float("loadMa", 100.0f);
  s->attr_time_scale = attr_init_float("timeScale", 1.0f);
  s->soc             = attr_read_float(s->attr_soc);
  s->last_soc_slider = s->soc;

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);

  bool chg = (pin_read(s->pin_chg) == HIGH);
  pin_dac_write(s->pin_bpos, soc_to_voltage(s->soc, chg));
  render_battery(s, chg);

  const timer_config_t t_cfg = { .callback = on_tick_1s, .user_data = s };
  timer_t t = timer_init(&t_cfg);
  timer_start(t, 1000000, true);
}