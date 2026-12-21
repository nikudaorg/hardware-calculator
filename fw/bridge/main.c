// bridge: host-driven hardware access firmware for the calc_ai RP2350B board.
// Line-oriented ASCII protocol over USB CDC. See tools/bridge.py for the host side.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/unique_id.h"
#include "hardware/watchdog.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/sync.h"
#include "hardware/structs/sio.h"
#include "hardware/clocks.h"
#include "board.h"
#include "app.h"
#include "graph.h"

// ---- pin map (from PCB netlist) ----
#define PIN_QSPI_SS2   0   // second flash CS, leave alone
#define PIN_CHG_STATE  1   // BQ24072 CHG#  (input)
#define PIN_CH_EN1     2   // BQ24072 EN1
#define PIN_CH_PGOOD   3   // BQ24072 PGOOD# (input)
#define PIN_CH_EN2     4   // BQ24072 EN2
#define PIN_CH_CE      5   // BQ24072 CE# (low = charge enable)
#define PIN_LT_INT     6   // LT7683 INT#
#define DB_GPIO_LO     7   // DB15 -> GPIO7 ... DB0 -> GPIO22 (reversed)
#define DB_MASK        (0xFFFFu << DB_GPIO_LO)
#define PIN_LT_WAIT    23
#define PIN_LT_A0      24
#define PIN_LT_WR      25
#define PIN_LT_RD      26
#define PIN_LT_CS      27
#define PIN_LT_RST     28
#define PIN_LT_MODE    29  // PSM[2]: 0 = 8080 parallel, 1 = 4-wire SPI
#define PIN_SDA        30  // i2c1
#define PIN_SCL        31
#define PIN_TOUCH_INT  33
#define PIN_PS_SYNC    41
#define PIN_PG         47

static const uint8_t ROW_PINS[7] = {40, 34, 36, 37, 35, 38, 32}; // BTN_ROW1..7
static const uint8_t COL_PINS[6] = {39, 42, 43, 44, 45, 46};     // BTN_COLUMN1..6

// ---- safety nets ----
void isr_hardfault(void) { reset_usb_boot(0, 0); }

static inline void dly(uint32_t cycles) { busy_wait_at_least_cycles(cycles); }
static uint32_t wr_delay = 6;   // cycles of strobe width (~40 ns at 150 MHz)

// ---- LT7683 8080 bus (bit-banged via SIO) ----
static inline uint32_t db_to_gpio(uint16_t v) {
    // DBn -> GPIO(22-n): reverse 16 bits then shift to GPIO7
    uint32_t r = __builtin_arm_rbit(v) >> 16;   // 16-bit reverse in low half
    return (r << DB_GPIO_LO) & DB_MASK;
}
static inline uint16_t gpio_to_db(uint32_t g) {
    uint32_t r = (g & DB_MASK) >> DB_GPIO_LO;
    return (uint16_t)(__builtin_arm_rbit(r) >> 16);
}
static inline void db_out(void)  { sio_hw->gpio_oe_set = DB_MASK; }
static inline void db_in(void)   { sio_hw->gpio_oe_clr = DB_MASK; }
static inline void db_put(uint16_t v) { sio_hw->gpio_togl = (sio_hw->gpio_out ^ db_to_gpio(v)) & DB_MASK; }

static bool use_wait = true;
static inline void wait_ready(void) {
    if (!use_wait) return;
    uint32_t t = 0;
    while (!gpio_get(PIN_LT_WAIT)) { if (++t > 2000000) break; }
}

static void lt_write(bool a0, uint16_t v) {
    wait_ready();
    gpio_put(PIN_LT_A0, a0);
    db_out(); db_put(v);
    gpio_put(PIN_LT_CS, 0);
    dly(2);
    gpio_put(PIN_LT_WR, 0);
    dly(wr_delay);
    gpio_put(PIN_LT_WR, 1);
    dly(2);
    gpio_put(PIN_LT_CS, 1);
    dly(wr_delay);
}
static uint16_t lt_read(bool a0) {
    wait_ready();
    gpio_put(PIN_LT_A0, a0);
    db_in();
    gpio_put(PIN_LT_CS, 0);
    dly(2);
    gpio_put(PIN_LT_RD, 0);
    dly(wr_delay + 4);
    uint16_t v = gpio_to_db(sio_hw->gpio_in);
    gpio_put(PIN_LT_RD, 1);
    dly(2);
    gpio_put(PIN_LT_CS, 1);
    dly(wr_delay);
    return v;
}
static inline void lt_cmd(uint8_t r)        { lt_write(0, r); }
static inline void lt_data(uint16_t v)      { lt_write(1, v); }
static inline uint16_t lt_status(void)      { return lt_read(0); }
static inline uint16_t lt_rdata(void)       { return lt_read(1); }
static inline void lt_wreg(uint8_t r, uint8_t v) { lt_cmd(r); lt_data(v); }
static inline uint8_t lt_rreg(uint8_t r)    { lt_cmd(r); return lt_rdata() & 0xFF; }

static void lt_bus_init(void) {
    for (uint p = DB_GPIO_LO; p < DB_GPIO_LO + 16; p++) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_set_slew_rate(p, GPIO_SLEW_RATE_FAST); }
    gpio_init(PIN_LT_WAIT); gpio_set_dir(PIN_LT_WAIT, GPIO_IN); gpio_pull_up(PIN_LT_WAIT);
    gpio_init(PIN_LT_INT);  gpio_set_dir(PIN_LT_INT, GPIO_IN);  gpio_pull_up(PIN_LT_INT);
    gpio_init(PIN_LT_A0); gpio_put(PIN_LT_A0, 0); gpio_set_dir(PIN_LT_A0, GPIO_OUT);
    gpio_init(PIN_LT_WR); gpio_put(PIN_LT_WR, 1); gpio_set_dir(PIN_LT_WR, GPIO_OUT);
    gpio_init(PIN_LT_RD); gpio_put(PIN_LT_RD, 1); gpio_set_dir(PIN_LT_RD, GPIO_OUT);
    gpio_init(PIN_LT_CS); gpio_put(PIN_LT_CS, 1); gpio_set_dir(PIN_LT_CS, GPIO_OUT);
    gpio_init(PIN_LT_MODE); gpio_put(PIN_LT_MODE, 0); gpio_set_dir(PIN_LT_MODE, GPIO_OUT);
}


// ================= LT7683 display driver (ported from tools/lt_init.py) =================
bool lcd_ready = false;
static uint8_t lt_rmw(uint8_t r, uint8_t clr, uint8_t set) { uint8_t v = (lt_rreg(r) & ~clr) | set; lt_wreg(r, v); return v; }
void lt_wait_busy(void) { uint32_t t = 0; while ((lt_status() & 0x08) && ++t < 200000) tight_loop_contents(); }
static bool lt_pll_ready(void) { for (int i = 0; i < 200; i++) { if (lt_rreg(0x01) & 0x80) return true; sleep_ms(1); } return false; }

bool lcd_init(bool flip) {
    gpio_put(PIN_LT_RST, 0); sleep_ms(100); watchdog_update(); gpio_put(PIN_LT_RST, 1); sleep_ms(100); watchdog_update();
    // wait for normal operation
    bool ok = false;
    for (int i = 0; i < 100 && !ok; i++) { if (!(lt_status() & 0x02)) { if (lt_rreg(0x01) & 0x80) ok = true; else lt_wreg(0x01, 0x80); } sleep_ms(5); }
    if (!ok) return false;
    lt_wreg(0x00, lt_rreg(0x00) | 0x01); for (int i = 0; i < 100 && (lt_rreg(0x00) & 0x01); i++) sleep_ms(1);   // soft reset
    // PLL: xi=12MHz. pclk N=12 R=6 OD=/4 -> 6 MHz ; mclk/cclk N=100 R=6 OD=/2 -> 100 MHz
    lt_wreg(0x05, (3 << 6) | (6 << 1) | 0); lt_wreg(0x06, 12);
    lt_wreg(0x07, (2 << 6) | (6 << 1) | 0); lt_wreg(0x08, 100);
    lt_wreg(0x09, (2 << 6) | (6 << 1) | 0); lt_wreg(0x0A, 100);
    lt_wreg(0x00, 0x80); lt_pll_ready();
    // SDRAM
    lt_wreg(0xE0, 0x29); lt_wreg(0xE1, 0x03); lt_wreg(0xE2, 0x1A); lt_wreg(0xE3, 0x06); lt_wreg(0xE4, 0x01);
    for (int i = 0; i < 1000 && !(lt_status() & 0x04); i++) sleep_ms(1);
    lt_rmw(0x01, 0x38, 0x01);              // 24-bit TFT, keypad off, 16-bit host bus
    lt_rmw(0x02, 0x86, 0x40);              // 16bpp direct, L->R T->B
    lt_rmw(0x03, 0x07, 0x00);              // graphic mode, SDRAM
    uint8_t r12 = 0x80 | (flip ? 0x18 : 0x00);   // pclk falling; flip = VDIR + HDIR
    lt_wreg(0x12, r12);
    lt_wreg(0x13, 0x03);                   // HS/VS low active, DE high
    // timing 320x240: hbp 43, hfp 8, hpw 8, vbp 12, vfp 8, vpw 4
    lt_wreg(0x14, LCD_W / 8 - 1); lt_wreg(0x15, LCD_W % 8);
    lt_wreg(0x1A, (LCD_H - 1) & 0xFF); lt_wreg(0x1B, (LCD_H - 1) >> 8);
    lt_wreg(0x16, 43 / 8 - 1); lt_wreg(0x17, 43 % 8);
    lt_wreg(0x18, 8 / 8 - 1); lt_wreg(0x19, 8 / 8 - 1);
    lt_wreg(0x1C, 12 - 1); lt_wreg(0x1D, 0); lt_wreg(0x1E, 8 - 1); lt_wreg(0x1F, 4 - 1);
    lt_rmw(0x10, 0x0D, 0x04);              // main window 16bpp, sync mode
    lt_rmw(0x5E, 0x07, 0x01);              // canvas block mode, 16bpp
    static const uint8_t z4[] = {0x20, 0x21, 0x22, 0x23, 0x26, 0x27, 0x28, 0x29, 0x50, 0x51, 0x52, 0x53, 0x56, 0x57, 0x58, 0x59};
    for (unsigned i = 0; i < sizeof z4; i++) lt_wreg(z4[i], 0);
    lt_wreg(0x24, LCD_W & 0xFF); lt_wreg(0x25, LCD_W >> 8); lt_wreg(0x54, LCD_W & 0xFF); lt_wreg(0x55, LCD_W >> 8);
    lt_wreg(0x5A, LCD_W & 0xFF); lt_wreg(0x5B, LCD_W >> 8); lt_wreg(0x5C, LCD_H & 0xFF); lt_wreg(0x5D, LCD_H >> 8);
    lt_wreg(0x12, r12 | 0x40);             // display on
    // backlight: PWM0 pin as GPIO-C7 high (TPS61040 EN); PWM1 timer duty 0 (dimming network -> full)
    lt_rmw(0x85, 0x03, 0x00); lt_rmw(0xF3, 0x80, 0x00); lt_rmw(0xF4, 0x00, 0x80);
    lt_rmw(0x85, 0x0C, 0x08); lt_wreg(0x8C, 0); lt_wreg(0x8D, 0); lt_wreg(0x8E, 0xFF); lt_wreg(0x8F, 0); lt_rmw(0x86, 0x70, 0x30);
    lcd_ready = true;
    return true;
}
uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
void gfx_fg(uint16_t c) { lt_wreg(0xD2, (c >> 8) & 0xF8); lt_wreg(0xD3, (c >> 3) & 0xFC); lt_wreg(0xD4, (c << 3) & 0xF8); }
void gfx_bg(uint16_t c) { lt_wreg(0xD5, (c >> 8) & 0xF8); lt_wreg(0xD6, (c >> 3) & 0xFC); lt_wreg(0xD7, (c << 3) & 0xF8); }
static void gfx_xy(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    lt_wreg(0x68, x0); lt_wreg(0x69, x0 >> 8); lt_wreg(0x6A, y0); lt_wreg(0x6B, y0 >> 8);
    lt_wreg(0x6C, x1); lt_wreg(0x6D, x1 >> 8); lt_wreg(0x6E, y1); lt_wreg(0x6F, y1 >> 8);
}
void gfx_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c) { gfx_fg(c); gfx_xy(x0, y0, x1, y1); lt_wreg(0x76, 0xE0); lt_wait_busy(); }
void gfx_box (uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c) { gfx_fg(c); gfx_xy(x0, y0, x1, y1); lt_wreg(0x76, 0xA0); lt_wait_busy(); }
void gfx_line(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t c) { gfx_fg(c); gfx_xy(x0, y0, x1, y1); lt_wreg(0x67, 0x80); lt_wait_busy(); }
void gfx_rrect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint8_t r, uint16_t c, bool fill) {
    gfx_fg(c); gfx_xy(x0, y0, x1, y1); lt_wreg(0x77, r); lt_wreg(0x78, 0); lt_wreg(0x79, r); lt_wreg(0x7A, 0); lt_wreg(0x76, fill ? 0xF0 : 0xB0); lt_wait_busy();
}
void gfx_ellipse(int cx, int cy, int rx, int ry, uint16_t c) {
    gfx_fg(c); lt_wreg(0x7B, cx); lt_wreg(0x7C, cx >> 8); lt_wreg(0x7D, cy); lt_wreg(0x7E, cy >> 8);
    lt_wreg(0x77, rx); lt_wreg(0x78, rx >> 8); lt_wreg(0x79, ry); lt_wreg(0x7A, ry >> 8); lt_wreg(0x76, 0x80); lt_wait_busy();
}
// ---- double buffering: draw into a back buffer, flip the main image address, keep the two in sync with a BTE copy ----
static uint32_t fb_show = 0, fb_draw = 0x40000; static bool dbuf_on = true; static int dbuf_depth;
static void lt_addr(uint8_t r, uint32_t a) { lt_wreg(r, a); lt_wreg(r + 1, a >> 8); lt_wreg(r + 2, a >> 16); lt_wreg(r + 3, a >> 24); }
static void bte_copy(uint32_t src, uint32_t dst) {
    lt_wait_busy();
    lt_wreg(0x91, 0xC2); lt_wreg(0x92, 0x25);                     // memory copy with ROP S0, 16bpp everywhere
    lt_addr(0x93, src); lt_wreg(0x97, LCD_W & 0xFF); lt_wreg(0x98, LCD_W >> 8); lt_wreg(0x99, 0); lt_wreg(0x9A, 0); lt_wreg(0x9B, 0); lt_wreg(0x9C, 0);
    lt_addr(0xA7, dst); lt_wreg(0xAB, LCD_W & 0xFF); lt_wreg(0xAC, LCD_W >> 8); lt_wreg(0xAD, 0); lt_wreg(0xAE, 0); lt_wreg(0xAF, 0); lt_wreg(0xB0, 0);
    lt_wreg(0xB1, LCD_W & 0xFF); lt_wreg(0xB2, LCD_W >> 8); lt_wreg(0xB3, LCD_H & 0xFF); lt_wreg(0xB4, LCD_H >> 8);
    lt_wreg(0x90, 0x10);
    uint32_t t = 0; while ((lt_rreg(0x90) & 0x10) && ++t < 400000) tight_loop_contents();
}
void gfx_begin(void) {
    if (!dbuf_on || !lcd_ready) return;
    if (dbuf_depth++ == 0) { bte_copy(fb_show, fb_draw); lt_addr(0x50, fb_draw); }
}
void gfx_end(void) {
    if (!dbuf_on || !lcd_ready || dbuf_depth == 0) return;
    if (--dbuf_depth) return;
    lt_wait_busy(); lt_addr(0x20, fb_draw);
    uint32_t o = fb_show; fb_show = fb_draw; fb_draw = o;
    lt_addr(0x50, fb_show);                                        // draws outside begin/end go straight to the screen
}
void gfx_dbuf(bool on) { dbuf_on = on; dbuf_depth = 0; lt_addr(0x50, fb_show); }
// size 16/24/32, sx/sy 1..4, bg < 0 -> transparent
void gfx_text(uint16_t x, uint16_t y, const char *s, uint16_t fg, int bg, uint8_t size, uint8_t sx, uint8_t sy) {
    lt_wait_busy(); gfx_fg(fg); if (bg >= 0) gfx_bg((uint16_t)bg);
    lt_rmw(0xCC, 0xF0, size == 24 ? 0x10 : size == 32 ? 0x20 : 0x00);
    lt_wreg(0xCD, (bg < 0 ? 0x40 : 0x00) | (((sx - 1) & 3) << 2) | ((sy - 1) & 3));
    lt_wreg(0xD0, 0);
    lt_wreg(0x63, x); lt_wreg(0x64, x >> 8); lt_wreg(0x65, y); lt_wreg(0x66, y >> 8);
    lt_rmw(0x03, 0x00, 0x04); lt_cmd(0x04);
    for (; *s; s++) { lt_data((uint8_t)*s); uint32_t t = 0; while ((lt_status() & 0x80) && ++t < 100000) ; }
    lt_wait_busy(); lt_rmw(0x03, 0x04, 0x00);
}

// ================= SC09B touch =================
#define SC09B_ADDR 0x40
bool touch_read(uint16_t *mask, uint8_t *cs, uint16_t *samp, uint8_t raw[4]) {
    uint8_t b[4], ptr = 0x08;
    // the SC09B keeps the last written register pointer (even across MCU resets): always re-point at 08h
    if (i2c_write_timeout_us(i2c1, SC09B_ADDR, &ptr, 1, false, 5000) != 1) return false;
    int r = i2c_read_timeout_us(i2c1, SC09B_ADDR, b, 4, false, 5000);
    if (r != 4) return false;
    // 08h: D4..D0 = CH0..CH4 ; 09h: D7..D4 = CH5..CH8
    uint16_t m = 0;
    for (int i = 0; i < 5; i++) if (b[0] & (0x10 >> i)) m |= 1u << i;
    for (int i = 0; i < 4; i++) if (b[1] & (0x80 >> i)) m |= 1u << (5 + i);
    *mask = m; *cs = b[2] >> 4; *samp = ((b[2] & 0x0F) << 8) | b[3];
    if (raw) memcpy(raw, b, 4);
    return true;
}

// ================= touch status screen =================
static bool touch_ui = false;
static uint16_t ui_mask = 0xFFFF; static uint8_t ui_raw[4]; static bool ui_int = true; static uint32_t ui_events = 0, ui_errs = 0;
static uint16_t ui_samp[9]; static uint32_t ui_samp_shown_at[9];
// on-screen layout mirrors the PCB: PAD3/PAD4 stacked at left edge, then PAD2 PAD1 PAD0 PAD8 PAD7 PAD6 PAD5 in a row
typedef struct { uint8_t ch; uint16_t x, y; } padpos_t;
#define BOX_W 34
#define BOX_H 36
static const padpos_t PADS[9] = { {3, 4, 46}, {4, 4, 96}, {2, 46, 71}, {1, 84, 71}, {0, 122, 71}, {8, 160, 71}, {7, 198, 71}, {6, 236, 71}, {5, 274, 71} };
#define C_BG rgb565(12, 16, 28)
#define C_BAR rgb565(20, 60, 80)
#define C_OFF rgb565(30, 38, 58)
#define C_ON rgb565(40, 220, 120)
#define C_TXT rgb565(235, 235, 235)
#define C_DIM rgb565(140, 150, 165)
#define C_ACC rgb565(0, 220, 200)

static void ui_draw_pad(int i, bool on) {
    const padpos_t *p = &PADS[i]; char l[8];
    gfx_rrect(p->x, p->y, p->x + BOX_W - 1, p->y + BOX_H - 1, 5, on ? C_ON : C_OFF, true);
    gfx_rrect(p->x, p->y, p->x + BOX_W - 1, p->y + BOX_H - 1, 5, on ? C_ON : C_DIM, false);
    snprintf(l, sizeof l, "P%d", p->ch);
    gfx_text(p->x + 9, p->y + 10, l, on ? C_BG : C_TXT, -1, 16, 1, 1);
}
static void ui_draw_samp(int i) {
    const padpos_t *p = &PADS[i]; char l[8];
    snprintf(l, sizeof l, "%04X", ui_samp[p->ch] & 0xFFF);
    gfx_text(p->x + 1, p->y + BOX_H + 2, l, C_DIM, C_BG, 16, 1, 1);
}
static void ui_draw_status(void) {
    char l[64];
    snprintf(l, sizeof l, "raw 08:%02X 09:%02X  INT=%d  ", ui_raw[0], ui_raw[1], ui_int);
    gfx_text(8, 156, l, C_TXT, C_BG, 16, 1, 1);
    snprintf(l, sizeof l, "mask ");
    for (int c = 8; c >= 0; c--) { size_t n = strlen(l); l[n] = (ui_mask >> c) & 1 ? '1' : '0'; l[n + 1] = 0; }
    snprintf(l + strlen(l), sizeof l - strlen(l), " (P8..P0)  ");
    gfx_text(8, 176, l, C_ACC, C_BG, 16, 1, 1);
    snprintf(l, sizeof l, "touched:");
    bool any = false;
    for (int c = 0; c < 9; c++) if ((ui_mask >> c) & 1) { snprintf(l + strlen(l), sizeof l - strlen(l), " P%d", c); any = true; }
    if (!any) strcat(l, " none");
    strcat(l, "            ");
    gfx_text(8, 196, l, any ? C_ON : C_DIM, C_BG, 16, 1, 1);
    snprintf(l, sizeof l, "events %lu  i2c errs %lu   ", (unsigned long)ui_events, (unsigned long)ui_errs);
    gfx_text(8, 220, l, C_DIM, C_BG, 16, 1, 1);
}
static void ui_full_draw(void) {
    gfx_fill(0, 0, LCD_W - 1, LCD_H - 1, C_BG);
    gfx_fill(0, 0, LCD_W - 1, 21, C_BAR);
    gfx_text(6, 3, "TOUCH  SC09B @0x40  I2C1", C_TXT, -1, 16, 1, 1);
    gfx_text(8, 28, "electrode headers, PCB order:", C_DIM, -1, 16, 1, 1);
    for (int i = 0; i < 9; i++) { ui_draw_pad(i, (ui_mask >> PADS[i].ch) & 1); ui_draw_samp(i); }
    gfx_line(0, 150, LCD_W - 1, 150, C_DIM);
    ui_draw_status();
}
static void touch_ui_start(void) {
    if (!lcd_ready && !lcd_init(true)) { printf("ERR lcd init\n"); return; }
    ui_mask = 0; memset(ui_raw, 0, 4); ui_int = gpio_get(PIN_TOUCH_INT); memset(ui_samp, 0, sizeof ui_samp);
    ui_full_draw(); touch_ui = true;
}
static void touch_ui_poll(void) {
    static absolute_time_t next; if (!time_reached(next)) return; next = make_timeout_time_ms(15);
    uint16_t mask, samp; uint8_t cs, raw[4];
    if (!touch_read(&mask, &cs, &samp, raw)) { ui_errs++; return; }
    bool intl = gpio_get(PIN_TOUCH_INT); bool changed = false;
    if (mask != ui_mask) {
        for (int i = 0; i < 9; i++) if (((mask ^ ui_mask) >> PADS[i].ch) & 1) ui_draw_pad(i, (mask >> PADS[i].ch) & 1);
        ui_events++; ui_mask = mask; changed = true;
        printf("TOUCH mask=%03X raw=%02X %02X INT=%d\n", mask, raw[0], raw[1], intl);
    }
    if (intl != ui_int || raw[0] != ui_raw[0] || raw[1] != ui_raw[1]) changed = true;
    ui_int = intl; memcpy(ui_raw, raw, 4);
    if (cs >= 4 && cs <= 12) {
        int ch = cs - 4; uint32_t now = to_ms_since_boot(get_absolute_time());
        if (samp != ui_samp[ch] && now - ui_samp_shown_at[ch] > 150) {
            ui_samp[ch] = samp; ui_samp_shown_at[ch] = now;
            for (int i = 0; i < 9; i++) if (PADS[i].ch == ch) ui_draw_samp(i);
        }
    }
    if (changed) ui_draw_status();
}

// ---- misc ----
static void out(uint p, bool v) { gpio_init(p); gpio_put(p, v); gpio_set_dir(p, GPIO_OUT); }
static void in_pu(uint p) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_pull_up(p); }
static void in_nopull(uint p) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_disable_pulls(p); }

static int hexval(const char *s) { return (int)strtoul(s, NULL, 16); }

static char line[4096];
static volatile uint32_t int_edges = 0;
static void int_irq(uint gpio, uint32_t events) { (void)gpio; (void)events; int_edges++; }
static void cmd_vsync(uint32_t ms) {
    // count VSYNC interrupts: INT# stays low until flag REG[0Ch] bit4 is cleared
    uint32_t n = 0;
    lt_wreg(0x0C, 0xFF);
    absolute_time_t end = make_timeout_time_ms(ms);
    absolute_time_t t0 = get_absolute_time();
    while (!time_reached(end)) {
        if (!gpio_get(PIN_LT_INT)) { n++; lt_wreg(0x0C, 0x10); }
        if ((n & 63) == 0) watchdog_update();
    }
    int64_t us = absolute_time_diff_us(t0, get_absolute_time());
    printf("VSYNC %lu in %lld us = %.2f Hz\n", (unsigned long)n, (long long)us, us ? n * 1e6 / us : 0.0);
}
static void cmd_intcount(uint32_t ms) {
    int_edges = 0;
    gpio_set_irq_enabled_with_callback(PIN_LT_INT, GPIO_IRQ_EDGE_FALL, true, &int_irq);
    absolute_time_t end = make_timeout_time_ms(ms);
    while (!time_reached(end)) { watchdog_update(); sleep_ms(10); }
    gpio_set_irq_enabled(PIN_LT_INT, GPIO_IRQ_EDGE_FALL, false);
    printf("EDGES %lu in %lu ms\n", (unsigned long)int_edges, (unsigned long)ms);
}

static void cmd_keys(void) {
    // drive one row low at a time, read columns with pull-ups; then the reverse.
    printf("KEYS");
    for (int r = 0; r < 7; r++) {
        for (int c = 0; c < 6; c++) in_pu(COL_PINS[c]);
        for (int rr = 0; rr < 7; rr++) in_nopull(ROW_PINS[rr]);
        out(ROW_PINS[r], 0); sleep_us(50);
        for (int c = 0; c < 6; c++) if (!gpio_get(COL_PINS[c])) printf(" R%dC%d", r + 1, c + 1);
        in_nopull(ROW_PINS[r]);
    }
    printf(" |");
    for (int c = 0; c < 6; c++) {
        for (int r = 0; r < 7; r++) in_pu(ROW_PINS[r]);
        for (int cc = 0; cc < 6; cc++) in_nopull(COL_PINS[cc]);
        out(COL_PINS[c], 0); sleep_us(50);
        for (int r = 0; r < 7; r++) if (!gpio_get(ROW_PINS[r])) printf(" C%dR%d", c + 1, r + 1);
        in_nopull(COL_PINS[c]);
    }
    printf("\n");
}

static void handle(char *l) {
    char *argv[64]; int argc = 0;
    for (char *t = strtok(l, " \t\r\n"); t && argc < 64; t = strtok(NULL, " \t\r\n")) argv[argc++] = t;
    if (argc == 0) return;
    const char *c = argv[0];
    if (!strcmp(c, "ping") || !strcmp(c, "?")) { printf("OK bridge v1\n"); return; }
    if (!strcmp(c, "bootsel")) { printf("OK bootsel\n"); sleep_ms(50); reset_usb_boot(0, 0); }
    if (!strcmp(c, "reboot"))  { printf("OK reboot\n"); sleep_ms(50); watchdog_reboot(0, 0, 10); while (1); }
    if (!strcmp(c, "st"))  { printf("%02X\n", lt_status() & 0xFF); return; }
    if (!strcmp(c, "st16")) { printf("%04X\n", lt_status()); return; }
    if (!strcmp(c, "wc") && argc > 1)  { lt_cmd(hexval(argv[1])); printf("OK\n"); return; }
    if (!strcmp(c, "wd") && argc > 1)  { for (int i = 1; i < argc; i++) lt_data(hexval(argv[i])); printf("OK\n"); return; }
    if (!strcmp(c, "wdn") && argc > 2) { uint32_t n = strtoul(argv[1], NULL, 10); uint16_t v = hexval(argv[2]);
        for (uint32_t i = 0; i < n; i++) { if ((i & 1023) == 0) watchdog_update(); lt_data(v); } printf("OK\n"); return; }
    if (!strcmp(c, "wdh") && argc > 1) { // packed hex words, 4 chars each, no spaces
        const char *s = argv[1]; size_t n = strlen(s) / 4; char b[5] = {0};
        for (size_t i = 0; i < n; i++) { memcpy(b, s + 4 * i, 4); lt_data(hexval(b)); if ((i & 1023) == 0) watchdog_update(); }
        printf("OK %u\n", (unsigned)n); return; }
    if (!strcmp(c, "rd"))  { int n = argc > 1 ? atoi(argv[1]) : 1; for (int i = 0; i < n; i++) printf("%04X ", lt_rdata()); printf("\n"); return; }
    if (!strcmp(c, "wr") && argc > 2)  { lt_wreg(hexval(argv[1]), hexval(argv[2])); printf("OK\n"); return; }
    if (!strcmp(c, "rr") && argc > 1)  { for (int i = 1; i < argc; i++) printf("%02X ", lt_rreg(hexval(argv[i]))); printf("\n"); return; }
    if (!strcmp(c, "dump")) { for (int r = 0; r < 256; r++) { if (r % 16 == 0) printf("%02X:", r); printf(" %02X", lt_rreg(r)); if (r % 16 == 15) printf("\n"); } return; }
    if (!strcmp(c, "wait")) { printf("WAIT=%d INT=%d\n", gpio_get(PIN_LT_WAIT), gpio_get(PIN_LT_INT)); return; }
    if (!strcmp(c, "usewait") && argc > 1) { use_wait = atoi(argv[1]); printf("OK\n"); return; }
    if (!strcmp(c, "wrdelay") && argc > 1) { wr_delay = atoi(argv[1]); printf("OK\n"); return; }
    if (!strcmp(c, "lt") && argc > 1) {
        if (!strcmp(argv[1], "hold"))    { gpio_put(PIN_LT_RST, 0); printf("OK\n"); return; }
        if (!strcmp(argv[1], "release")) { gpio_put(PIN_LT_RST, 1); printf("OK\n"); return; }
        if (!strcmp(argv[1], "reset"))   { gpio_put(PIN_LT_RST, 0); sleep_ms(100); watchdog_update(); gpio_put(PIN_LT_RST, 1); sleep_ms(100); watchdog_update(); printf("OK st=%02X\n", lt_status() & 0xFF); return; }
        if (!strcmp(argv[1], "mode") && argc > 2) { gpio_put(PIN_LT_MODE, atoi(argv[2])); printf("OK\n"); return; }
    }
    if (!strcmp(c, "gpio") && argc > 2) {
        uint p = atoi(argv[1]); const char *op = argv[2];
        if (!strcmp(op, "in"))  { in_nopull(p); printf("OK\n"); return; }
        if (!strcmp(op, "pu"))  { in_pu(p); printf("OK\n"); return; }
        if (!strcmp(op, "pd"))  { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_pull_down(p); printf("OK\n"); return; }
        if (!strcmp(op, "hi"))  { out(p, 1); printf("OK\n"); return; }
        if (!strcmp(op, "lo"))  { out(p, 0); printf("OK\n"); return; }
        if (!strcmp(op, "rd"))  { printf("%d\n", gpio_get(p)); return; }
    }
    if (!strcmp(c, "gpioall")) { uint64_t v = gpio_get_all64(); for (int p = 0; p < 48; p++) printf("%d", (int)((v >> p) & 1)); printf("\n"); return; }
    if (!strcmp(c, "charger") && argc > 1) {
        int m = atoi(argv[1]); // 100 / 500 / 1500(ilim) / 0 (standby)
        if (m == 100)  { gpio_put(PIN_CH_EN1, 0); gpio_put(PIN_CH_EN2, 0); }
        if (m == 500)  { gpio_put(PIN_CH_EN1, 1); gpio_put(PIN_CH_EN2, 0); }
        if (m == 1500) { gpio_put(PIN_CH_EN1, 0); gpio_put(PIN_CH_EN2, 1); }
        if (m == 0)    { gpio_put(PIN_CH_EN1, 1); gpio_put(PIN_CH_EN2, 1); }
        printf("OK\n"); return; }
    if (!strcmp(c, "power")) { printf("PG=%d PGOOD#=%d CHG#=%d WAIT=%d INT=%d TOUCH_INT=%d\n", gpio_get(PIN_PG), gpio_get(PIN_CH_PGOOD), gpio_get(PIN_CHG_STATE), gpio_get(PIN_LT_WAIT), gpio_get(PIN_LT_INT), gpio_get(PIN_TOUCH_INT)); return; }
    if (!strcmp(c, "keys")) { cmd_keys(); return; }
    if (!strcmp(c, "key") && argc > 2) { app_inject_key(atoi(argv[1]), atoi(argv[2])); printf("OK\n"); return; }
    if (!strcmp(c, "kscan")) { uint64_t a, b; app_scan_raw(&a, &b); printf("rows-low:%012llX cols-low:%012llX\n", (unsigned long long)a, (unsigned long long)b); return; }
    if (!strcmp(c, "app")) { int on = argc > 1 ? atoi(argv[1]) : 1; if (on) { touch_ui = false; app_start(); printf("OK app on\n"); } else { app_stop(); printf("OK app off\n"); } return; }
    if (!strcmp(c, "expr")) { printf("%s\n", app_expr()); return; }
    if (!strcmp(c, "tape")) { app_dump(); return; }
    if (!strcmp(c, "gdump")) { graph_dump(); return; }
    if (!strcmp(c, "dbuf")) { gfx_dbuf(argc > 1 ? atoi(argv[1]) : 1); printf("OK\n"); return; }
    if (!strcmp(c, "lcdinit")) { bool flip = argc > 1 ? atoi(argv[1]) : 1; printf(lcd_init(flip) ? "OK st=%02X\n" : "ERR st=%02X\n", lt_status() & 0xFF); return; }
    if (!strcmp(c, "touch")) { uint16_t m, s; uint8_t cs, raw[4]; if (touch_read(&m, &cs, &s, raw)) printf("mask=%03X raw=%02X %02X %02X %02X cs=%d samp=%03X INT=%d\n", m, raw[0], raw[1], raw[2], raw[3], cs, s, gpio_get(PIN_TOUCH_INT)); else printf("ERR i2c\n"); return; }
    if (!strcmp(c, "touchui")) { int on = argc > 1 ? atoi(argv[1]) : 1; if (on) { app_stop(); touch_ui_start(); printf("OK touchui on\n"); } else { touch_ui = false; printf("OK touchui off\n"); } return; }
    if (!strcmp(c, "fill") && argc > 5) { gfx_fill(atoi(argv[1]), atoi(argv[2]), atoi(argv[3]), atoi(argv[4]), hexval(argv[5])); printf("OK\n"); return; }
    if (!strcmp(c, "text") && argc > 4) { char buf[128] = ""; for (int i = 4; i < argc; i++) { strncat(buf, argv[i], sizeof buf - strlen(buf) - 2); if (i + 1 < argc) strcat(buf, " "); } gfx_text(atoi(argv[1]), atoi(argv[2]), buf, hexval(argv[3]), -1, 16, 1, 1); printf("OK\n"); return; }
    if (!strcmp(c, "vsync")) { cmd_vsync(argc > 1 ? strtoul(argv[1], NULL, 10) : 1000); return; }
    if (!strcmp(c, "intcount")) { cmd_intcount(argc > 1 ? strtoul(argv[1], NULL, 10) : 1000); return; }
    if (!strcmp(c, "i2c") && argc > 1) {
        if (!strcmp(argv[1], "scan")) { printf("I2C:"); for (int a = 0x08; a < 0x78; a++) { uint8_t d; int r = i2c_read_timeout_us(i2c1, a, &d, 1, false, 2000); if (r >= 0) printf(" %02X", a); } printf("\n"); return; }
        if (!strcmp(argv[1], "r") && argc > 4) { uint8_t a = hexval(argv[2]), reg = hexval(argv[3]); int n = atoi(argv[4]); uint8_t buf[64]; if (n > 64) n = 64;
            int r = i2c_write_timeout_us(i2c1, a, &reg, 1, false, 5000); if (r < 0) { printf("ERR w %d\n", r); return; }
            r = i2c_read_timeout_us(i2c1, a, buf, n, false, 20000); if (r < 0) { printf("ERR r %d\n", r); return; }
            for (int i = 0; i < r; i++) printf("%02X ", buf[i]); printf("\n"); return; }
        if (!strcmp(argv[1], "rn") && argc > 3) { uint8_t a = hexval(argv[2]); int n = atoi(argv[3]); uint8_t buf[64]; if (n > 64) n = 64;
            int r = i2c_read_timeout_us(i2c1, a, buf, n, false, 20000); if (r < 0) { printf("ERR r %d\n", r); return; }
            for (int i = 0; i < r; i++) printf("%02X ", buf[i]); printf("\n"); return; }
        if (!strcmp(argv[1], "w") && argc > 3) { uint8_t a = hexval(argv[2]); uint8_t buf[64]; int n = 0; for (int i = 3; i < argc && n < 64; i++) buf[n++] = hexval(argv[i]);
            int r = i2c_write_timeout_us(i2c1, a, buf, n, false, 20000); printf(r < 0 ? "ERR %d\n" : "OK %d\n", r); return; }
    }
    if (!strcmp(c, "info")) {
        char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1]; pico_get_unique_board_id_string(id, sizeof id);
        printf("id=%s clk=%lu wr_delay=%lu use_wait=%d\n", id, clock_get_hz(clk_sys), wr_delay, use_wait); return; }
    printf("ERR unknown: %s\n", c);
}

int main(void) {
    if (watchdog_caused_reboot() && !watchdog_hw->scratch[0]) reset_usb_boot(0, 0);
    watchdog_hw->scratch[0] = 0;
    // charger: 500 mA input limit, charging enabled
    out(PIN_CH_EN2, 0); out(PIN_CH_EN1, 1); out(PIN_CH_CE, 0);
    in_nopull(PIN_CHG_STATE); in_nopull(PIN_CH_PGOOD); in_nopull(PIN_PG); in_pu(PIN_TOUCH_INT);
    out(PIN_LT_RST, 0);      // LT7683 in reset until host says otherwise
    lt_bus_init();
    i2c_init(i2c1, 100 * 1000);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C); gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA); gpio_pull_up(PIN_SCL);
    watchdog_enable(8000, true);
    stdio_init_all();
    size_t n = 0;
    sleep_ms(400); watchdog_update();   // SC09B needs ~300 ms after power-up
    app_start();
    while (true) {
        watchdog_update();
        if (touch_ui) touch_ui_poll();
        app_poll();
        int ch = getchar_timeout_us(app_running() || touch_ui ? 1000 : 100000);
        if (ch == PICO_ERROR_TIMEOUT) continue;
        if (ch == '\n' || ch == '\r') { line[n] = 0; if (n) handle(line); n = 0; continue; }
        if (n < sizeof line - 1) line[n++] = (char)ch;
    }
}
