#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 104
#define FB_H 104

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_cs, pin_sa0, pin_int1;
  uint32_t a_x, a_y, a_z;
  uint8_t reg;
  bool auto_inc;
  bool expect_reg;
  uint8_t ctrl1, ctrl4;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} lis3dh_t;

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

static void render_lis3dh(lis3dh_t *s) {
  const rgba_t pcb   = { 0xA8, 0x1D, 0x22, 0xFF };
  const rgba_t edge  = { 0x70, 0x12, 0x16, 0xFF };
  const rgba_t ic    = { 0x1C, 0x1E, 0x22, 0xFF };
  const rgba_t gold  = { 0xD8, 0xB2, 0x4C, 0xFF };
  const rgba_t white = { 0xF2, 0xF2, 0xF2, 0xFF };
  const rgba_t track = { 0x52, 0x0D, 0x10, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, edge);
  fill_rect(s->px, 2, 2, FB_W - 4, FB_H - 4, pcb);
  for (int i = 0; i < 6; i++) {
    fill_circle(s->px, 6, 12 + i * 16, 3, gold);
    fill_circle(s->px, FB_W - 7, 12 + i * 16, 3, gold);
  }
  fill_rect(s->px, 36, 20, 32, 32, ic);
  fill_circle(s->px, 41, 25, 2, white);
  fill_rect(s->px, 50, 36, 12, 2, white);
  fill_rect(s->px, 50, 26, 2, 12, white);

  float x = attr_read_float(s->a_x), y = attr_read_float(s->a_y), z = attr_read_float(s->a_z);
  float mag = sqrtf(x * x + y * y + z * z);
  bool shock = fabsf(mag - 1.0f) > 0.45f;
  pin_write(s->pin_int1, shock ? HIGH : LOW);

  fill_circle(s->px, 82, 24, 4, shock ? (rgba_t){0xFC, 0xC9, 0x34, 0xFF} : (rgba_t){0x81, 0xC9, 0x95, 0xFF});
  int wm = (int)(fminf(mag / 2.5f, 1.0f) * 72.0f);
  if (wm < 2) wm = 2;
  fill_rect(s->px, 16, 74, 72, 14, track);
  fill_rect(s->px, 16, 74, wm, 14, shock ? (rgba_t){0xFC, 0xC9, 0x34, 0xFF} : white);

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static bool on_connect(void *ud, uint32_t addr, bool read) {
  lis3dh_t *s = (lis3dh_t *)ud;
  if (pin_read(s->pin_cs) == LOW) return false;
  uint32_t my_addr = (pin_read(s->pin_sa0) == HIGH) ? 0x19 : 0x18;
  if (addr != my_addr) return false;
  if (!read) s->expect_reg = true;
  return true;
}

static bool on_write(void *ud, uint8_t data) {
  lis3dh_t *s = (lis3dh_t *)ud;
  if (s->expect_reg) {
    s->auto_inc = (data & 0x80) != 0;
    s->reg = data & 0x7F;
    s->expect_reg = false;
  } else {
    if (s->reg == 0x20) s->ctrl1 = data;
    else if (s->reg == 0x23) s->ctrl4 = data;
    if (s->auto_inc) s->reg = (s->reg + 1) & 0x7F;
  }
  return true;
}

static uint8_t on_read(void *ud) {
  lis3dh_t *s = (lis3dh_t *)ud;
  uint8_t r = s->reg;
  if (s->auto_inc) s->reg = (s->reg + 1) & 0x7F;

  if (r == 0x0F) return 0x33;
  if (r == 0x20) return s->ctrl1;
  if (r == 0x23) return s->ctrl4;
  if (r >= 0x28 && r <= 0x2D) {
    int16_t raw[3] = {
      (int16_t)((int16_t)lroundf(attr_read_float(s->a_x) * 1000.0f) << 4),
      (int16_t)((int16_t)lroundf(attr_read_float(s->a_y) * 1000.0f) << 4),
      (int16_t)((int16_t)lroundf(attr_read_float(s->a_z) * 1000.0f) << 4)
    };
    int idx = (r - 0x28) / 2;
    bool msb = ((r - 0x28) & 1) != 0;
    return msb ? (uint8_t)((raw[idx] >> 8) & 0xFF) : (uint8_t)(raw[idx] & 0xFF);
  }
  return 0x00;
}

static void on_timer(void *ud) { render_lis3dh((lis3dh_t *)ud); }

void chip_init(void) {
  lis3dh_t *s = (lis3dh_t *)calloc(1, sizeof(lis3dh_t));
  s->pin_cs   = pin_init("CS", INPUT_PULLUP);
  s->pin_sa0  = pin_init("SA0", INPUT_PULLDOWN);
  s->pin_int1 = pin_init("INT1", OUTPUT_LOW);
  pin_init("INT2", OUTPUT_LOW);
  pin_init("ADC1", ANALOG); pin_init("ADC2", ANALOG); pin_init("ADC3", ANALOG);

  s->a_x = attr_init_float("shockX", 0.00f);
  s->a_y = attr_init_float("shockY", 0.00f);
  s->a_z = attr_init_float("shockZ", 1.00f);

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  render_lis3dh(s);

  const i2c_config_t i2c_cfg = {
    .address = 0, .scl = pin_init("SCL", INPUT_PULLUP), .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_connect, .read = on_read, .write = on_write, .user_data = s
  };
  i2c_init(&i2c_cfg);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 120000, true);
}
