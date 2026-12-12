#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 96
#define FB_H 96

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_sd;
  pin_t pin_lr;
  uint32_t a_spl;
  uint32_t a_wind;
  uint32_t tick;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} inmp441_t;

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

static void update_inmp441(inmp441_t *s) {
  s->tick++;
  float base_db = attr_read_float(s->a_spl);
  float wind_db = attr_read_float(s->a_wind);
  float total_db = base_db + wind_db + 0.4f * sinf((float)s->tick * 0.35f);
  if (total_db < 30.0f) total_db = 30.0f;
  if (total_db > 120.0f) total_db = 120.0f;

  float v_out = ((total_db - 30.0f) / 90.0f) * 3.3f;
  pin_dac_write(s->pin_sd, v_out);

  const rgba_t bg     = { 0xE6, 0xEA, 0xEE, 0xFF };
  const rgba_t rim    = { 0x2B, 0x2E, 0x35, 0xFF };
  const rgba_t pcb    = { 0x15, 0x17, 0x1C, 0xFF };
  const rgba_t gold   = { 0xD9, 0xB1, 0x3B, 0xFF };
  const rgba_t gold_h = { 0xF0, 0xD0, 0x6A, 0xFF };
  const rgba_t port   = { 0x08, 0x09, 0x0B, 0xFF };
  const rgba_t cap    = { 0x8C, 0x68, 0x42, 0xFF };
  const rgba_t silver = { 0xCC, 0xD0, 0xD6, 0xFF };
  const rgba_t track  = { 0x26, 0x29, 0x30, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, bg);
  fill_circle(s->px, 48, 48, 45, rim);
  fill_circle(s->px, 48, 48, 43, pcb);
  for (int i = 0; i < 3; i++) {
    int y = 26 + i * 22;
    fill_circle(s->px, 14, y, 3, gold);
    fill_circle(s->px, 82, y, 3, gold);
  }
  fill_circle(s->px, 48, 42, 16, gold);
  fill_circle(s->px, 48, 42, 13, gold_h);
  fill_circle(s->px, 48, 42, 10, gold);
  fill_circle(s->px, 48, 42, 6, port);
  fill_rect(s->px, 40, 14, 16, 6, silver);
  fill_rect(s->px, 43, 14, 10, 6, cap);

  int wv = (int)((total_db - 30.0f) / 90.0f * 48.0f);
  if (wv < 2) wv = 2; if (wv > 48) wv = 48;
  rgba_t vc = (total_db > 85.0f) ? (rgba_t){0xEE, 0x44, 0x33, 0xFF} :
              (total_db > 70.0f) ? (rgba_t){0xFC, 0xC9, 0x34, 0xFF} :
                                   (rgba_t){0x34, 0xC7, 0x59, 0xFF};
  fill_rect(s->px, 24, 68, 48, 8, track);
  fill_rect(s->px, 24, 68, wv, 8, vc);

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static void on_timer(void *ud) { update_inmp441((inmp441_t *)ud); }

void chip_init(void) {
  inmp441_t *s = (inmp441_t *)calloc(1, sizeof(inmp441_t));
  pin_init("SCK", INPUT); pin_init("WS", INPUT);
  s->pin_lr = pin_init("L/R", INPUT_PULLDOWN);
  s->pin_sd = pin_init("SD", ANALOG);

  s->a_spl  = attr_init_float("splDb", 46.0f);
  s->a_wind = attr_init_float("windRumbleDb", 0.0f);

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  update_inmp441(s);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 50000, true);
}
