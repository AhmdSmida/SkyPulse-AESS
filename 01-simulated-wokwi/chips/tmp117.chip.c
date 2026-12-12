#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#define FB_W 96
#define FB_H 96

typedef struct { uint8_t r, g, b, a; } rgba_t;

typedef struct {
  pin_t pin_alert;
  pin_t pin_add0;
  uint8_t fixed_addr;
  uint32_t attr_temp;
  uint8_t reg;
  uint8_t byte_idx;
  uint8_t write_buf[2];
  uint16_t cfg_reg;
  int16_t high_lim;
  int16_t low_lim;
  buffer_t fb;
  rgba_t px[FB_W * FB_H];
} tmp117_t;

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

static void update_alert_and_render(tmp117_t *s) {
  float t = attr_read_float(s->attr_temp);
  int16_t raw = (int16_t)lroundf(t * 128.0f);
  bool alert_on = (raw > s->high_lim) || (raw < s->low_lim);

  pin_mode(s->pin_alert, alert_on ? OUTPUT_LOW : INPUT);

  const rgba_t pcb    = { 0x1A, 0x1D, 0x22, 0xFF };
  const rgba_t edge   = { 0x30, 0x35, 0x3F, 0xFF };
  const rgba_t slot   = { 0x0B, 0x0C, 0x0E, 0xFF };
  const rgba_t ic     = { 0x2A, 0x2E, 0x36, 0xFF };
  const rgba_t gold   = { 0xD8, 0xB2, 0x4C, 0xFF };
  const rgba_t led_ok = { 0x2E, 0xC4, 0x62, 0xFF };
  const rgba_t led_al = { 0xF0, 0x32, 0x28, 0xFF };
  const rgba_t track  = { 0x2B, 0x30, 0x3A, 0xFF };

  fill_rect(s->px, 0, 0, FB_W, FB_H, edge);
  fill_rect(s->px, 2, 2, FB_W - 4, FB_H - 4, pcb);

  rgba_t badge = (s->fixed_addr == 0x48) ? (rgba_t){0x12, 0xB5, 0xCB, 0xFF} :
                 (s->fixed_addr == 0x49) ? (rgba_t){0xFA, 0x90, 0x3E, 0xFF} :
                                           (rgba_t){0xC5, 0x8A, 0xF9, 0xFF};
  fill_rect(s->px, 16, 6, 64, 5, badge);
  for (int i = 0; i < 6; i++) fill_circle(s->px, 6, 12 + i * 14, 3, gold);
  fill_circle(s->px, 82, 22, 6, gold);
  fill_circle(s->px, 82, 22, 3, slot);
  fill_circle(s->px, 82, 56, 4, alert_on ? led_al : led_ok);
  fill_rect(s->px, 28, 22, 38, 4, slot);
  fill_rect(s->px, 28, 58, 38, 4, slot);
  fill_rect(s->px, 28, 26, 4, 32, slot);
  fill_rect(s->px, 62, 26, 4, 32, slot);
  fill_rect(s->px, 39, 34, 16, 16, ic);
  fill_rect(s->px, 41, 36, 3, 3, gold);

  int wt = (int)((t + 40.0f) / 165.0f * 72.0f);
  if (wt < 2) wt = 2; if (wt > 72) wt = 72;
  rgba_t bar_c = alert_on ? led_al : (t > 55.0f ? (rgba_t){0xFA, 0x90, 0x3E, 0xFF} : (rgba_t){0x1A, 0x73, 0xE8, 0xFF});
  fill_rect(s->px, 16, 74, 72, 12, track);
  fill_rect(s->px, 16, 74, wt, 12, bar_c);

  buffer_write(s->fb, 0, (uint8_t *)s->px, FB_W * FB_H * 4);
}

static bool on_connect(void *ud, uint32_t addr, bool read) {
  tmp117_t *s = (tmp117_t *)ud;
  if (addr != s->fixed_addr) return false;
  s->byte_idx = 0; (void)read; return true;
}

static bool on_write(void *ud, uint8_t data) {
  tmp117_t *s = (tmp117_t *)ud;
  if (s->byte_idx == 0) { s->reg = data; s->byte_idx = 1; }
  else if (s->byte_idx == 1) { s->write_buf[0] = data; s->byte_idx = 2; }
  else {
    s->write_buf[1] = data;
    uint16_t val = ((uint16_t)s->write_buf[0] << 8) | s->write_buf[1];
    if (s->reg == 0x01) s->cfg_reg = val;
    else if (s->reg == 0x02) s->high_lim = (int16_t)val;
    else if (s->reg == 0x03) s->low_lim = (int16_t)val;
    s->byte_idx = 1;
  }
  return true;
}

static uint8_t on_read(void *ud) {
  tmp117_t *s = (tmp117_t *)ud;
  uint16_t word = 0x0000;
  float t = attr_read_float(s->attr_temp);
  int16_t raw = (int16_t)lroundf(t * 128.0f);

  switch (s->reg) {
    case 0x00: word = (uint16_t)raw; break;
    case 0x01:
      word = s->cfg_reg | (1u << 13);
      if (raw > s->high_lim) word |= (1u << 15);
      if (raw < s->low_lim)  word |= (1u << 14);
      break;
    case 0x02: word = (uint16_t)s->high_lim; break;
    case 0x03: word = (uint16_t)s->low_lim; break;
    case 0x0F: word = 0x0117; break;
    default:   word = 0x0000; break;
  }
  uint8_t out = (s->byte_idx == 0) ? (uint8_t)(word >> 8) : (uint8_t)(word & 0xFF);
  s->byte_idx ^= 1;
  return out;
}

static void on_timer(void *ud) { update_alert_and_render((tmp117_t *)ud); }

void chip_init(void) {
  tmp117_t *s = (tmp117_t *)calloc(1, sizeof(tmp117_t));
  s->pin_alert  = pin_init("ALERT", INPUT);
  s->pin_add0   = pin_init("ADD0", INPUT);
  s->fixed_addr = (uint8_t)attr_read(attr_init("addr", 72));
  s->attr_temp  = attr_init_float("temperature", 38.0f);
  s->cfg_reg    = 0x0220;
  s->high_lim   = 65 * 128;
  s->low_lim    = 0;

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  update_alert_and_render(s);

  const i2c_config_t i2c_cfg = {
    .address = 0, .scl = pin_init("SCL", INPUT_PULLUP), .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_connect, .read = on_read, .write = on_write, .user_data = s
  };
  i2c_init(&i2c_cfg);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = s };
  timer_start(timer_init(&tcfg), 120000, true);
}
