#pragma once
#include <stdint.h>
#include <stdbool.h>
#define LCD_W 320
#define LCD_H 240
extern bool lcd_ready;
bool lcd_init(bool flip);
uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b);
void gfx_fg(uint16_t c); void gfx_bg(uint16_t c);
void gfx_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c);
void gfx_box(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c);
void gfx_line(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c);
void gfx_rrect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint8_t r, uint16_t c, bool fill);
void gfx_text(uint16_t x, uint16_t y, const char *s, uint16_t fg, int bg, uint8_t size, uint8_t sx, uint8_t sy);
void lt_wait_busy(void);
void gfx_begin(void); void gfx_end(void); void gfx_dbuf(bool on);   // nestable frame bracket (double buffering)
void gfx_ellipse(int cx, int cy, int rx, int ry, uint16_t c);
bool touch_read(uint16_t *mask, uint8_t *cs, uint16_t *samp, uint8_t raw[4]);
