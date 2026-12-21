#pragma once
#include <stdint.h>
#include <stdbool.h>
// 2D math renderer for the linear expression syntax used by calc.c.
// size = 24 (12x24 main font, 8x16 scripts) or 16 (8x16 main, 8x16 scripts raised).
typedef struct { int16_t x, ytop, h; } cpos_t;       // cursor cell for a source index (x = left edge)
int pretty_measure(const char *src, int size, int *height);   // returns width; *height = pixels above the baseline
int pretty_last_descent(void);                                   // pixels below the baseline of the last measured/drawn expression
// Draw with bottom-left origin (x, ybottom). If pos != NULL it receives len+1 entries (index len = end position).
// Items whose x range falls outside [clip_x0, clip_x1] are skipped (used for horizontal scrolling).
void pretty_draw(const char *src, int x, int ybottom, int size, uint16_t color, cpos_t *pos, int clip_x0, int clip_x1);
