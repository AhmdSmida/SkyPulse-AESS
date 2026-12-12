#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define SRAM_SIZE_BYTES (16U * 1024U * 1024U) // 16 MB (128 Mbit)
#define SRAM_ADDR_MASK  (SRAM_SIZE_BYTES - 1U)
#define FB_W 96
#define FB_H 56

typedef struct {
  pin_t pin_cs;
  spi_dev_t spi;
  uint8_t *mem;
  uint8_t io_byte;
  uint8_t state;      // 0=opcode, 1=addr2, 2=addr1, 3=addr0, 4=data
  uint8_t opcode;     // 0x02=WRITE, 0x03=READ, 0x9F=RDID
  uint32_t addr;
  uint32_t highest_addr;
  uint32_t byte_counter;
  buffer_t fb;
  uint32_t pixels[FB_W * FB_H];
} spi_sram_t;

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

static void render_sram_ic(spi_sram_t *s, bool active) {
  fill_rect(s->pixels, 0, 0, FB_W, FB_H, rgba(20, 24, 32, 255));

  // Silver SOIC-8 pins top & bottom
  for (int i = 0; i < 4; i++) {
    int px = 14 + i * 20;
    fill_rect(s->pixels, px, 2, 8, 6, rgba(195, 205, 215, 255));
    fill_rect(s->pixels, px, FB_H - 8, 8, 6, rgba(195, 205, 215, 255));
  }

  // Dark epoxy IC package + pin-1 dot
  fill_rect(s->pixels, 8, 8, FB_W - 16, FB_H - 16, rgba(36, 42, 54, 255));
  fill_rect(s->pixels, 12, 12, 4, 4, rgba(210, 215, 225, 255));

  // SPI Activity LED (Cyan when CS active)
  fill_rect(s->pixels, FB_W - 18, 12, 6, 6,
            active ? rgba(0, 230, 255, 255) : rgba(25, 50, 65, 255));

  // Live Memory Fill Bar (shows pass buffer usage out of 16 MB)
  fill_rect(s->pixels, 14, 30, 68, 10, rgba(14, 18, 26, 255));
  float ratio = (float)s->highest_addr / (float)SRAM_SIZE_BYTES;
  if (ratio > 1.0f) ratio = 1.0f;
  int bar_w = (int)(ratio * 64.0f);
  if (bar_w < 2 && s->highest_addr > 0) bar_w = 2;
  fill_rect(s->pixels, 16, 32, bar_w, 6, rgba(64, 196, 255, 255));

  buffer_write(s->fb, 0, s->pixels, sizeof(s->pixels));
}

static void on_spi_done(void *user_data, uint8_t *buffer, uint32_t count) {
  spi_sram_t *s = (spi_sram_t *)user_data;
  if (count == 0 || pin_read(s->pin_cs) == HIGH) return;

  uint8_t rx = buffer[0];
  s->byte_counter++;

  if (s->state == 0) {
    s->opcode = rx;
    s->addr   = 0;
    if (rx == 0x9F) {
      s->io_byte = 0x0D; // Manufacturer ID
      s->state   = 4;
    } else {
      s->io_byte = 0xFF;
      s->state   = 1;
    }
  } else if (s->state == 1) {
    s->addr  = ((uint32_t)rx << 16);
    s->state = 2;
  } else if (s->state == 2) {
    s->addr |= ((uint32_t)rx << 8);
    s->state = 3;
  } else if (s->state == 3) {
    s->addr = (s->addr | (uint32_t)rx) & SRAM_ADDR_MASK;
    s->state = 4;
    if (s->opcode == 0x03 && s->mem != NULL) {
      s->io_byte = s->mem[s->addr];
    }
  } else {
    if (s->opcode == 0x02 && s->mem != NULL) {
      s->mem[s->addr] = rx;
      if (s->addr > s->highest_addr) s->highest_addr = s->addr;
      s->addr = (s->addr + 1U) & SRAM_ADDR_MASK;
    } else if (s->opcode == 0x03 && s->mem != NULL) {
      s->addr = (s->addr + 1U) & SRAM_ADDR_MASK;
      s->io_byte = s->mem[s->addr];
    } else if (s->opcode == 0x9F) {
      s->io_byte = 0x5D; // Device ID
    }
  }

  if (pin_read(s->pin_cs) == LOW) {
    spi_start(s->spi, &s->io_byte, 1);
  }
}

static void on_cs_change(void *user_data, pin_t pin, uint32_t value) {
  spi_sram_t *s = (spi_sram_t *)user_data;
  (void)pin;
  if (value == LOW) {
    s->state   = 0;
    s->opcode  = 0;
    s->io_byte = 0xFF;
    spi_start(s->spi, &s->io_byte, 1);
    render_sram_ic(s, true);
  } else {
    spi_stop(s->spi);
    render_sram_ic(s, false);
  }
}

void chip_init(void) {
  spi_sram_t *s = (spi_sram_t *)calloc(1, sizeof(spi_sram_t));
  s->mem = (uint8_t *)calloc(1, SRAM_SIZE_BYTES);

  pin_init("VCC", INPUT);
  pin_init("GND", INPUT);
  s->pin_cs = pin_init("CS", INPUT_PULLUP);
  pin_t sck  = pin_init("SCK", INPUT);
  pin_t mosi = pin_init("MOSI", INPUT);
  pin_t miso = pin_init("MISO", OUTPUT);

  const spi_config_t spi_cfg = {
    .sck       = sck,
    .mosi      = mosi,
    .miso      = miso,
    .mode      = 0,
    .done      = on_spi_done,
    .user_data = s,
  };
  s->spi = spi_init(&spi_cfg);

  const pin_watch_config_t watch_cfg = {
    .edge       = BOTH,
    .pin_change = on_cs_change,
    .user_data  = s,
  };
  pin_watch(s->pin_cs, &watch_cfg);

  uint32_t w = FB_W, h = FB_H;
  s->fb = framebuffer_init(&w, &h);
  render_sram_ic(s, false);
}