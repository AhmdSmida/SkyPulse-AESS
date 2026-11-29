#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 128
#define FB_H 144

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_a0, pin_pv, pin_cri, pin_war, pin_tc;
  uint32_t a_i1, a_v1, a_i2, a_v2, a_i3, a_v3;
  uint8_t reg;
  uint8_t byte_idx;
  uint16_t cfg_reg;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} ina3221_t;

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

static void update_and_render(ina3221_t *s) {
  float i1 = attr_read_float(s->a_i1), v1 = attr_read_float(s->a_v1);
  float i2 = attr_read_float(s->a_i2), v2 = attr_read_float(s->a_v2);
  float i3 = attr_read_float(s->a_i3), v3 = attr_read_float(s->a_v3);

  bool cri_fault = (i1 < 20.0f) || (i1 > 320.0f) || (v2 < 4.75f);
  bool war_fault = (v2 < 4.85f) || (i3 < 30.0f) || (i3 > 350.0f);
  bool pv_ok     = (v1 >= 4.5f) && (v2 >= 4.75f) && (v3 >= 10.0f);

  pin_mode(s->pin_cri, cri_fault ? OUTPUT_LOW : INPUT);
  pin_mode(s->pin_war, war_fault ? OUTPUT_LOW : INPUT);
  pin_mode(s->pin_pv,  pv_ok ? INPUT : OUTPUT_LOW);

  const rgba_t pcb    = { 0x52, 0x22, 0x7C, 0xFF };
  const rgba_t edge   = { 0x34, 0x13, 0x52, 0xFF };
  const rgba_t term   = { 0x1E, 0x8E, 0x4E, 0xFF };
  const rgba_t screw  = { 0xC4, 0xC9, 0xCE, 0xFF };
  const rgba_t shunt  = { 0x18, 0x1A, 0x1E, 0xFF };
  const rgba_t silver = { 0xD2, 0xD6, 0xDC, 0xFF };
  const rgba_t gold   = { 0xD8, 0xB2, 0x4C, 0xFF };
  const rgba_t track  = { 0x2A, 0x10, 0x42, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, edge);
  fill_rect(s->px, 2, 2, FB_W - 4, FB_H - 4, pcb);
  for (int i = 0; i < 10; i++) fill_circle(s->px, 6, 10 + i * 13, 2, gold);
  for (int ch = 0; ch < 3; ch++) {
    int y = 18 + ch * 32;
    fill_rect(s->px, 94, y, 28, 24, term);
    fill_circle(s->px, 108, y + 6, 4, screw);
    fill_circle(s->px, 108, y + 18, 4, screw);
    fill_rect(s->px, 66, y + 5, 22, 14, silver);
    fill_rect(s->px, 70, y + 5, 14, 14, shunt);
  }
  fill_rect(s->px, 28, 42, 26, 26, shunt);
  fill_circle(s->px, 33, 47, 2, silver);

  fill_circle(s->px, 24, 18, 3, pv_ok ? (rgba_t){0x2E, 0xD4, 0x6A, 0xFF} : (rgba_t){0x30, 0x35, 0x3A, 0xFF});
  fill_circle(s->px, 36, 18, 3, cri_fault ? (rgba_t){0xF2, 0x35, 0x2A, 0xFF} : (rgba_t){0x30, 0x35, 0x3A, 0xFF});
  fill_circle(s->px, 48, 18, 3, war_fault ? (rgba_t){0xFA, 0xB0, 0x28, 0xFF} : (rgba_t){0x30, 0x35, 0x3A, 0xFF});
  fill_circle(s->px, 60, 18, 3, (rgba_t){0x1A, 0x73, 0xE8, 0xFF});

  int w1 = (int)(fminf(i1 / 400.0f, 1.0f) * 102.0f);
  int w2 = (int)(fminf(i2 / 1600.0f, 1.0f) * 102.0f);
  int w3 = (int)(fminf(i3 / 400.0f, 1.0f) * 102.0f);
  if (w1 < 2) w1 = 2; if (w2 < 2) w2 = 2; if (w3 < 2) w3 = 2;

  fill_rect(s->px, 14, 114, 102, 6, track); fill_rect(s->px, 14, 114, w1, 6, (i1 < 20.0f) ? (rgba_t){0xF2, 0x35, 0x2A, 0xFF} : (rgba_t){0x12, 0xB5, 0xCB, 0xFF});
  fill_rect(s->px, 14, 123, 102, 6, track); fill_rect(s->px, 14, 123, w2, 6, (v2 < 4.75f) ? (rgba_t){0xF2, 0x35, 0x2A, 0xFF} : (rgba_t){0xFA, 0x90, 0x3E, 0xFF});
  fill_rect(s->px, 14, 132, 102, 6, track); fill_rect(s->px, 14, 132, w3, 6, (i3 < 30.0f) ? (rgba_t){0xFA, 0xB0, 0x28, 0xFF} : (rgba_t){0x81, 0xC9, 0x95, 0xFF});

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static uint16_t encode_shunt_ma(float ma) {
  int16_t steps = (int16_t)lroundf(ma / 0.4f);
  if (steps > 4095) steps = 4095;
  if (steps < -4096) steps = -4096;
  return (uint16_t)(steps << 3);
}

static uint16_t encode_bus_v(float volts) {
  int16_t steps = (int16_t)lroundf((volts * 1000.0f) / 8.0f);
  if (steps < 0) steps = 0;
  if (steps > 4095) steps = 4095;
  return (uint16_t)(steps << 3);
}

static bool on_connect(void *ud, uint32_t addr, bool read) {
  ina3221_t *s = (ina3221_t *)ud;
  uint32_t my_addr = (pin_read(s->pin_a0) == HIGH) ? 0x41 : 0x40;
  if (addr != my_addr) return false;
  s->byte_idx = 0; (void)read; return true;
}

static bool on_write(void *ud, uint8_t data) {
  ina3221_t *s = (ina3221_t *)ud;
  if (s->byte_idx == 0) { s->reg = data; s->byte_idx = 1; }
  return true;
}

static uint8_t on_read(void *ud) {
  ina3221_t *s = (ina3221_t *)ud;
  uint16_t w = 0x0000;
  switch (s->reg) {
    case 0x00: w = s->cfg_reg; break;
    case 0x01: w = encode_shunt_ma(attr_read_float(s->a_i1)); break;
    case 0x02: w = encode_bus_v(attr_read_float(s->a_v1)); break;
    case 0x03: w = encode_shunt_ma(attr_read_float(s->a_i2)); break;
    case 0x04: w = encode_bus_v(attr_read_float(s->a_v2)); break;
    case 0x05: w = encode_shunt_ma(attr_read_float(s->a_i3)); break;
    case 0x06: w = encode_bus_v(attr_read_float(s->a_v3)); break;
    case 0xFE: w = 0x5449; break;
    case 0xFF: w = 0x3220; break;
    default:   w = 0x0000; break;
  }
  uint8_t out = (s->byte_idx == 0) ? (uint8_t)(w >> 8) : (uint8_t)(w & 0xFF);
  s->byte_idx ^= 1;
  return out;
}

static void on_timer(void *ud) { update_and_render((ina3221_t *)ud); }

void chip_init(void) {
  ina3221_t *s = (ina3221_t *)calloc(1, sizeof(ina3221_t));
  s->pin_a0  = pin_init("A0", INPUT_PULLDOWN);
  s->pin_pv  = pin_init("PV", INPUT);
  s->pin_cri = pin_init("CRI", INPUT);
  s->pin_war = pin_init("WAR", INPUT);
  s->pin_tc  = pin_init("TC", INPUT);
  pin_init("VPU", INPUT);

  s->a_i1 = attr_init_float("lnaCurrentMa", 145.0f); s->a_v1 = attr_init_float("lnaVoltageV", 5.0f);
  s->a_i2 = attr_init_float("piCurrentMa", 850.0f);  s->a_v2 = attr_init_float("piVoltageV", 5.05f);
  s->a_i3 = attr_init_float("fanCurrentMa", 120.0f); s->a_v3 = attr_init_float("fanVoltageV", 12.0f);
  s->cfg_reg = 0x7127;

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  update_and_render(s);

  const i2c_config_t i2c_cfg = {
    .address = 0, .scl = pin_init("SCL", INPUT_PULLUP), .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_connect, .read = on_read, .write = on_write, .user_data = s
  };
  i2c_init(&i2c_cfg);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 120000, true);
}
