#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 112
#define FB_H 120

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_ps, pin_sdo1, pin_sdo2, pin_int1, pin_int3;
  uint32_t a_ax, a_ay, a_az, a_gx, a_gy, a_gz;
  uint8_t active_dev;
  uint8_t reg;
  bool expect_reg;
  uint8_t acc_range;
  uint8_t acc_pwr_ctrl;
  uint8_t gyro_range;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} bmi088_t;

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

static void render_bmi088(bmi088_t *s) {
  const rgba_t pcb   = { 0x10, 0x3D, 0x7E, 0xFF };
  const rgba_t edge  = { 0x0A, 0x26, 0x52, 0xFF };
  const rgba_t ic    = { 0x1A, 0x1C, 0x20, 0xFF };
  const rgba_t gold  = { 0xD8, 0xB2, 0x4C, 0xFF };
  const rgba_t white = { 0xF0, 0xF4, 0xF8, 0xFF };
  const rgba_t track = { 0x09, 0x20, 0x45, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, edge);
  fill_rect(s->px, 2, 2, FB_W - 4, FB_H - 4, pcb);
  for (int i = 0; i < 7; i++) {
    fill_circle(s->px, 6, 12 + i * 16, 3, gold);
    fill_circle(s->px, FB_W - 7, 12 + i * 16, 3, gold);
  }
  fill_rect(s->px, 38, 18, 36, 46, ic);
  fill_circle(s->px, 43, 23, 2, white);
  fill_rect(s->px, 55, 42, 14, 2, white); fill_rect(s->px, 66, 40, 3, 6, white);
  fill_rect(s->px, 55, 28, 2, 16, white); fill_rect(s->px, 53, 28, 6, 3, white);

  float ax = attr_read_float(s->a_ax), ay = attr_read_float(s->a_ay), az = attr_read_float(s->a_az);
  float gx = attr_read_float(s->a_gx), gy = attr_read_float(s->a_gy), gz = attr_read_float(s->a_gz);
  float amag = sqrtf(ax * ax + ay * ay + az * az);
  float vib  = fabsf(amag - 1.0f);
  float gmag = sqrtf(gx * gx + gy * gy + gz * gz);

  pin_write(s->pin_int1, (vib > 0.5f) ? HIGH : LOW);
  pin_write(s->pin_int3, (gmag > 15.0f) ? HIGH : LOW);

  int wa = (int)(fminf(amag / 4.0f, 1.0f) * 80.0f);
  int wg = (int)(fminf(gmag / 150.0f, 1.0f) * 80.0f);
  if (wa < 2) wa = 2; if (wg < 2) wg = 2;

  rgba_t ca = (vib > 0.5f) ? (rgba_t){0xEE, 0x44, 0x33, 0xFF} : (rgba_t){0x12, 0xB5, 0xCB, 0xFF};
  rgba_t cg = (gmag > 15.0f) ? (rgba_t){0xFA, 0x90, 0x3E, 0xFF} : (rgba_t){0x81, 0xC9, 0x95, 0xFF};

  fill_rect(s->px, 16, 78, 80, 12, track); fill_rect(s->px, 16, 78, wa, 12, ca);
  fill_rect(s->px, 16, 96, 80, 12, track); fill_rect(s->px, 16, 96, wg, 12, cg);

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static bool on_connect(void *ud, uint32_t addr, bool read) {
  bmi088_t *s = (bmi088_t *)ud;
  if (pin_read(s->pin_ps) == LOW) return false;
  uint32_t acc_addr  = (pin_read(s->pin_sdo1) == HIGH) ? 0x19 : 0x18;
  uint32_t gyro_addr = (pin_read(s->pin_sdo2) == HIGH) ? 0x69 : 0x68;
  if (addr == acc_addr) s->active_dev = 1;
  else if (addr == gyro_addr) s->active_dev = 2;
  else return false;
  if (!read) s->expect_reg = true;
  return true;
}

static bool on_write(void *ud, uint8_t data) {
  bmi088_t *s = (bmi088_t *)ud;
  if (s->expect_reg) { s->reg = data; s->expect_reg = false; }
  else {
    if (s->active_dev == 1) {
      if (s->reg == 0x41) s->acc_range = data & 0x03;
      else if (s->reg == 0x7D) s->acc_pwr_ctrl = data;
    } else if (s->active_dev == 2) {
      if (s->reg == 0x0F) s->gyro_range = data & 0x07;
    }
    s->reg++;
  }
  return true;
}

static uint8_t on_read(void *ud) {
  bmi088_t *s = (bmi088_t *)ud;
  uint8_t r = s->reg++;
  if (s->active_dev == 1) {
    if (r == 0x00) return 0x1E;
    if (r == 0x41) return s->acc_range;
    if (r == 0x7D) return s->acc_pwr_ctrl;
    if (r >= 0x12 && r <= 0x17) {
      static const float lsb_g[4] = { 10920.0f, 5460.0f, 2730.0f, 1365.0f };
      float scale = lsb_g[s->acc_range & 0x03];
      int16_t xyz[3] = {
        (int16_t)lroundf(attr_read_float(s->a_ax) * scale),
        (int16_t)lroundf(attr_read_float(s->a_ay) * scale),
        (int16_t)lroundf(attr_read_float(s->a_az) * scale)
      };
      int idx = (r - 0x12) / 2;
      bool msb = ((r - 0x12) & 1) != 0;
      return msb ? (uint8_t)((xyz[idx] >> 8) & 0xFF) : (uint8_t)(xyz[idx] & 0xFF);
    }
  } else if (s->active_dev == 2) {
    if (r == 0x00) return 0x0F;
    if (r == 0x0F) return s->gyro_range;
    if (r >= 0x02 && r <= 0x07) {
      static const float lsb_dps[5] = { 16.384f, 32.768f, 65.536f, 131.072f, 262.144f };
      float scale = lsb_dps[(s->gyro_range <= 4) ? s->gyro_range : 0];
      int16_t xyz[3] = {
        (int16_t)lroundf(attr_read_float(s->a_gx) * scale),
        (int16_t)lroundf(attr_read_float(s->a_gy) * scale),
        (int16_t)lroundf(attr_read_float(s->a_gz) * scale)
      };
      int idx = (r - 0x02) / 2;
      bool msb = ((r - 0x02) & 1) != 0;
      return msb ? (uint8_t)((xyz[idx] >> 8) & 0xFF) : (uint8_t)(xyz[idx] & 0xFF);
    }
  }
  return 0x00;
}

static void on_timer(void *ud) { render_bmi088((bmi088_t *)ud); }

void chip_init(void) {
  bmi088_t *s = (bmi088_t *)calloc(1, sizeof(bmi088_t));
  s->pin_ps = pin_init("PS", INPUT_PULLUP);
  s->pin_sdo1 = pin_init("SDO1", INPUT_PULLDOWN);
  s->pin_sdo2 = pin_init("SDO2", INPUT_PULLDOWN);
  pin_init("CSB1", INPUT_PULLUP); pin_init("CSB2", INPUT_PULLUP);
  s->pin_int1 = pin_init("INT1", OUTPUT_LOW); pin_init("INT2", OUTPUT_LOW);
  s->pin_int3 = pin_init("INT3", OUTPUT_LOW); pin_init("INT4", OUTPUT_LOW);

  s->a_ax = attr_init_float("accelX", 0.04f); s->a_ay = attr_init_float("accelY", -0.02f); s->a_az = attr_init_float("accelZ", 1.00f);
  s->a_gx = attr_init_float("gyroX", 0.2f);   s->a_gy = attr_init_float("gyroY", -0.1f);   s->a_gz = attr_init_float("gyroZ", 0.0f);
  s->acc_range = 0x01;

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  render_bmi088(s);

  const i2c_config_t i2c_cfg = {
    .address = 0, .scl = pin_init("SCx", INPUT_PULLUP), .sda = pin_init("SDx", INPUT_PULLUP),
    .connect = on_connect, .read = on_read, .write = on_write, .user_data = s
  };
  i2c_init(&i2c_cfg);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 120000, true);
}
