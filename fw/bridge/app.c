// calc_ai prototype: single-frame computation tape with equations, systems, forms, bin and menu.
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "board.h"
#include "app.h"
#include "calc.h"
#include "pretty.h"
#include "graph.h"

// ---------------- key matrix ----------------
static const uint8_t ROW_PIN[7] = {40, 34, 36, 37, 35, 38, 32};
static const uint8_t COL_PIN[6] = {39, 42, 43, 44, 45, 46};
#define NKEYS 42
#define KEY(r, c) ((r) * 6 + (c))
static void pin_in(uint p, bool pu) { gpio_init(p); gpio_set_dir(p, GPIO_IN); if (pu) gpio_pull_up(p); else gpio_disable_pulls(p); }
static void pin_low(uint p) { gpio_init(p); gpio_put(p, 0); gpio_set_dir(p, GPIO_OUT); }
static uint64_t scan_dir(const uint8_t *drive, int nd, const uint8_t *sense, int ns, bool drive_is_row) {
    uint64_t m = 0;
    for (int i = 0; i < nd; i++) pin_in(drive[i], false);
    for (int j = 0; j < ns; j++) pin_in(sense[j], true);
    busy_wait_us(20);
    for (int i = 0; i < nd; i++) {
        pin_low(drive[i]); busy_wait_us(15);
        for (int j = 0; j < ns; j++) if (!gpio_get(sense[j])) m |= 1ull << (drive_is_row ? KEY(i, j) : KEY(j, i));
        pin_in(drive[i], false);
    }
    return m;
}
void app_scan_raw(uint64_t *rows_low, uint64_t *cols_low) { *rows_low = scan_dir(ROW_PIN, 7, COL_PIN, 6, true); *cols_low = scan_dir(COL_PIN, 6, ROW_PIN, 7, false); }
static uint64_t scan_all(void) { uint64_t a, b; app_scan_raw(&a, &b); return a | b; }

// ---------------- key legend ----------------
enum { K_NONE = 0, K_CHAR, K_TOKEN, K_SHIFT, K_ALPHA, K_STORE, K_EQ, K_ENTER, K_BACK, K_TOOLS, K_MENU, K_LEFT, K_RIGHT, K_SOFT };
typedef struct { uint8_t kind; const char *ins; const char *shift_ins; char alpha; const char *name; } keydef_t;
static const keydef_t KEYS[NKEYS] = {
    {K_SOFT, 0, 0, 'a', "a"}, {K_SOFT, 0, 0, 'b', "b"}, {K_SOFT, 0, 0, 'c', "c"}, {K_SOFT, 0, 0, 'd', "d"}, {K_TOOLS, 0, 0, 0, "tools"}, {K_MENU, 0, 0, 0, "menu"},
    {K_ALPHA, 0, 0, 0, "TYPE"}, {K_STORE, 0, "M", 'e', "store"}, {K_TOKEN, "log(", "\x01", 'f', "log"}, {K_TOKEN, "ln(", "\x02", 'g', "ln"}, {K_EQ, 0, 0, 0, "="}, {K_TOKEN, "\xf0", "e", 0, "pi"},
    {K_SHIFT, 0, 0, 0, "shift"}, {K_TOKEN, "sin(", "asin(", 'h', "sin"}, {K_TOKEN, "cos(", "acos(", 'i', "cos"}, {K_TOKEN, "tan(", "atan(", 'j', "tan"}, {K_TOKEN, "sqrt(", "root(", 0, "sqrt"}, {K_CHAR, "\xb2", "^", 0, "x2"},
    {K_CHAR, "7", 0, 'm', "7"}, {K_LEFT, 0, 0, 0, "left"}, {K_CHAR, "8", 0, 'n', "8"}, {K_CHAR, "9", 0, 'o', "9"}, {K_RIGHT, 0, 0, 0, "right"}, {K_BACK, 0, 0, 0, "back"},
    {K_CHAR, "4", 0, 'p', "4"}, {K_CHAR, "5", 0, 'q', "5"}, {K_CHAR, "6", 0, 'r', "6"}, {K_CHAR, "\xd7", 0, 's', "mul"}, {K_CHAR, "/", 0, 't', "div"}, {K_ENTER, 0, 0, 0, "enter"},
    {K_CHAR, "1", 0, 'u', "1"}, {K_CHAR, "2", 0, 'v', "2"}, {K_CHAR, "3", 0, 'w', "3"}, {K_CHAR, "+", 0, 'x', "+"}, {K_CHAR, "-", 0, 'y', "-"}, {K_NONE, 0, 0, 0, ""},
    {K_CHAR, "0", 0, 'z', "0"}, {K_CHAR, ".", ",", 0, "."}, {K_CHAR, "E", 0, 0, "E"}, {K_CHAR, "(", "[", 0, "("}, {K_CHAR, ")", "]", 0, ")"}, {K_NONE, 0, 0, 0, ""},
};

// ---------------- colours (housing: charcoal + coral, light grey keys) ----------------
#define C_BG     rgb565(38, 38, 38)
#define C_BG2    rgb565(52, 52, 52)
#define C_TXT    rgb565(236, 236, 236)
#define C_DIM    rgb565(150, 150, 150)
#define C_CORAL  rgb565(216, 101, 75)
#define C_CORAL2 rgb565(240, 140, 115)
#define C_INK    rgb565(28, 28, 28)
#define C_KEY    rgb565(218, 218, 218)

// ---------------- model ----------------
#define EXPR_MAX 120
#define NEL 24
#define NLINES 5
enum { EL_CALC, EL_ERROR, EL_SOLVED, EL_UNSOLVED, EL_SYSTEM, EL_FUNC };
typedef struct { char text[40]; uint8_t size; bool right; uint16_t color; } line_t;
typedef struct {
    uint8_t type; char dep; char input[EXPR_MAX];
    line_t lines[NLINES]; uint8_t nlines; uint16_t height;
    double value; uint8_t form;                 // CALC
    uint32_t unknowns; double sols[3][3]; uint8_t nsol;   // SOLVED / SYSTEM
    uint8_t neq; char eqs[4][EXPR_MAX];          // SYSTEM
} element_t;
enum { MODE_NORMAL, MODE_MENU, MODE_BIN, MODE_TOOLS, MODE_GRAPH, MODE_MEM };
static struct {
    bool running; calc_state_t cs;
    element_t el[NEL]; int nel; int view;        // view = index of bottom-most visible element (nel-1 = live)
    char expr[EXPR_MAX]; int cur;
    bool shift, alpha, sto; bool just_done; int mode;
    bool sys_on; char sys_eq[6][EXPR_MAX]; int sys_n; int sys_el;
    char bin[6][EXPR_MAX]; int bin_n; char clip[EXPR_MAX]; int mem_sel;
    char flash[40]; uint32_t flash_until; uint32_t overlay_until; char overlay_msg[40];
    int notice_var;                               // letter index of a stored variable present in input, or -1
    int xt_cycle; uint32_t xt_t; bool last_was_xt;
    uint64_t keys_down, keys_prev[3]; int scan_idx;
    uint16_t touch_mask; int slider_last; uint32_t slider_t, slider_hold_t, slider_rep_t; bool slider_moved;
    uint32_t back_down_t; bool back_long_done;
    cpos_t cpos[EXPR_MAX + 1];
} S;

#define Y_TOP 0
#define Y_TAPE0 22
#define Y_TAPE1 172
#define Y_INPUT 178
#define Y_SOFT 216

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
static void flash(const char *m) { snprintf(S.flash, sizeof S.flash, "%s", m); S.flash_until = now_ms() + 2500; }
static void draw_overlay(void) {
    const char *m = S.overlay_msg;
    gfx_rrect(24, 90, 295, 150, 8, C_CORAL, true);
    gfx_text(160 - 8 * strlen(m) / 2, 104, m, C_INK, -1, 16, 1, 1);
    gfx_text(160 - 8 * 11 / 2, 126, "(prototype)", C_INK, -1, 16, 1, 1);
}
static void overlay(const char *m) { snprintf(S.overlay_msg, sizeof S.overlay_msg, "%s", m); S.overlay_until = now_ms() + 1800; }

// ---------------- element construction ----------------
static element_t *el_new(uint8_t type, const char *input) {
    if (S.nel == NEL) { memmove(S.el, S.el + 1, sizeof(element_t) * (NEL - 1)); S.nel--; if (S.sys_el >= 0) S.sys_el--; }
    element_t *e = &S.el[S.nel++]; memset(e, 0, sizeof *e); e->type = type; snprintf(e->input, EXPR_MAX, "%s", input);
    S.view = S.nel - 1; return e;
}
static void el_line(element_t *e, const char *t, uint8_t size, bool right, uint16_t color) {
    if (e->nlines == NLINES) return;
    line_t *l = &e->lines[e->nlines++]; snprintf(l->text, sizeof l->text, "%s", t); l->size = size; l->right = right; l->color = color;
}
static void el_finish(element_t *e) { int h = 8; for (int i = 0; i < e->nlines; i++) { int lh; pretty_measure(e->lines[i].text, e->lines[i].size, &lh); int d = pretty_last_descent(); if (lh < e->lines[i].size) lh = e->lines[i].size; h += lh + d + 2; } e->height = h; }
static void unknown_list(uint32_t mask, char *out, int n, const char *sep) {
    out[0] = 0; for (int i = 0; i < CALC_NVARS; i++) if (mask & (1u << i)) { char t[8]; snprintf(t, sizeof t, "%s%c = ?", out[0] ? sep : "", calc_var_char(i)); strncat(out, t, n - strlen(out) - 1); }
}
static void el_build(element_t *e) {       // (re)build display lines from data
    e->nlines = 0; char b[40], v[32];
    switch (e->type) {
        case EL_CALC:
            el_line(e, e->input, 16, false, C_DIM);
            calc_format_form(e->value, e->form, v, sizeof v); snprintf(b, sizeof b, "= %s", v); el_line(e, b, 24, true, C_TXT); break;
        case EL_ERROR:
            el_line(e, e->input, 16, false, C_DIM); el_line(e, e->lines[1].text[0] ? e->lines[1].text : "error", 16, true, C_CORAL2); break;
        case EL_SOLVED: case EL_SYSTEM: {
            if (e->type == EL_SYSTEM) { snprintf(b, sizeof b, "system: %d eq, %d unk", e->neq, __builtin_popcount(e->unknowns)); el_line(e, b, 16, false, C_CORAL2); }
            else el_line(e, e->input, 16, false, C_DIM);
            if (e->nsol == 0) { unknown_list(e->unknowns, b, sizeof b, "   "); el_line(e, b, 24, true, C_CORAL); if (e->type == EL_SYSTEM) el_line(e, "add another equation", 16, true, C_DIM); break; }
            for (int s = 0; s < e->nsol && s < 3; s++) {
                b[0] = 0; int c = 0;
                for (int i = 0; i < CALC_NVARS; i++) if (e->unknowns & (1u << i)) { calc_format_form(e->sols[s][c++], e->form, v, sizeof v); char t[40]; snprintf(t, sizeof t, "%s%c = %s", b[0] ? "  " : "", calc_var_char(i), v); strncat(b, t, sizeof b - strlen(b) - 1); }
                el_line(e, b, 24, true, C_CORAL); }
            if (e->nsol > 3) { snprintf(b, sizeof b, "+%d more", e->nsol - 3); el_line(e, b, 16, true, C_DIM); }
            break; }
        case EL_FUNC:
            snprintf(b, sizeof b, "%c = %.34s", e->dep ? e->dep : 'y', e->input); el_line(e, b, 16, false, C_TXT);
            el_line(e, "function of x    d: GRAPH", 16, true, C_DIM); break;
        case EL_UNSOLVED:
            el_line(e, e->input, 16, false, C_DIM); unknown_list(e->unknowns, b, sizeof b, "   "); el_line(e, b, 24, true, C_CORAL);
            el_line(e, S.sys_on ? "added to system" : "d: SYSTEM to add equations", 16, true, C_DIM); break;
    }
    el_finish(e);
}

// ---------------- drawing ----------------
static void draw_top(void) {
    gfx_fill(0, 0, LCD_W - 1, 20, C_BG2);
    char l[48]; uint32_t t = now_ms();
    if (S.flash[0] && t < S.flash_until) { pretty_draw(S.flash, 6, 18, 16, C_CORAL2, NULL, 0, LCD_W); return; }
    if (S.notice_var >= 0) { char v[24]; calc_format(S.cs.vars[S.notice_var], v, sizeof v); snprintf(l, sizeof l, "%c = %s stored  (a: free it)", calc_var_char(S.notice_var), v); pretty_draw(l, 6, 18, 16, C_CORAL2, NULL, 0, LCD_W); return; }
    snprintf(l, sizeof l, "%s%s%s%s%s", S.cs.deg ? "DEG" : "RAD", S.shift ? "  SHIFT" : "", S.alpha ? "  ALPHA" : "", S.sto ? "  STO->?" : "", S.sys_on ? "  SYSTEM" : "");
    gfx_text(6, 2, l, C_TXT, -1, 16, 1, 1);
    int nvar = 0; for (int i = 0; i < CALC_NVARS; i++) if (S.cs.defined[i]) nvar++;
    snprintf(l, sizeof l, "vars:%d  %d/%d", nvar, S.view + 1, S.nel);
    gfx_text(LCD_W - 6 - 8 * strlen(l), 2, l, C_DIM, -1, 16, 1, 1);
}
static void draw_tape(void) {
    gfx_fill(0, Y_TAPE0, LCD_W - 1, Y_TAPE1, C_BG);
    int y = Y_TAPE1; int i = S.view;
    for (; i >= 0; i--) {
        element_t *e = &S.el[i];
        if (y - e->height < Y_TAPE0) break;
        int top = y - e->height;
        if (e->type == EL_SYSTEM || e->type == EL_SOLVED || e->type == EL_UNSOLVED) gfx_fill(0, top + 4, 2, y - 4, C_CORAL);
        int ly = top + 4;
        for (int k = 0; k < e->nlines; k++) {
            line_t *l = &e->lines[k]; int h; int w = pretty_measure(l->text, l->size, &h); int d = pretty_last_descent(); if (h < l->size) h = l->size;
            int x = l->right ? LCD_W - 8 - w : 8; if (x < 8) x = 8;
            pretty_draw(l->text, x, ly + h, l->size, l->color, NULL, 0, LCD_W);
            ly += h + d + 2;
        }
        gfx_line(8, y - 1, LCD_W - 9, y - 1, C_BG2);
        y = top;
    }
    if (i >= 0) { char t[16]; snprintf(t, sizeof t, "^ %d more", i + 1); gfx_text(LCD_W - 8 - 8 * strlen(t), Y_TAPE0 + 1, t, C_DIM, -1, 16, 1, 1); }
    if (S.view < S.nel - 1) gfx_text(8, Y_TAPE1 - 16, "v newer", C_CORAL2, -1, 16, 1, 1);
}
static void draw_input(void) {
    gfx_fill(0, Y_INPUT - 6, LCD_W - 1, Y_SOFT - 3, C_BG);
    gfx_fill(0, Y_INPUT - 6, LCD_W - 1, Y_INPUT - 5, S.sys_on ? C_CORAL : C_BG2);
    int len = strlen(S.expr);
    if (len == 0) { gfx_text(8, Y_INPUT + 6, S.sys_on ? "next equation..." : "", C_DIM, -1, 16, 1, 1); gfx_fill(8, Y_INPUT + 27, 19, Y_INPUT + 29, C_CORAL); return; }
    int h; int w = pretty_measure(S.expr, 24, &h);
    // measure pass for cursor x (draw off-screen clip), then choose scroll offset so the cursor is visible
    pretty_draw(S.expr, 0, 0, 24, C_TXT, S.cpos, 1, 0);
    int cx = S.cpos[S.cur].x, off = 0;
    if (cx - off > LCD_W - 24) off = cx - (LCD_W - 24);
    if (w <= LCD_W - 16) off = 0;
    int yb = Y_INPUT + 26;
    pretty_draw(S.expr, 8 - off, yb, 24, C_TXT, S.cpos, 2, LCD_W - 2);
    if (off > 0) gfx_text(0, Y_INPUT + 6, "<", C_CORAL2, -1, 16, 1, 1);
    if (8 - off + w > LCD_W - 2) gfx_text(LCD_W - 8, Y_INPUT + 6, ">", C_CORAL2, -1, 16, 1, 1);
    cpos_t *p = &S.cpos[S.cur]; int x0 = p->x; if (x0 < 2) x0 = 2; if (x0 > LCD_W - 4) x0 = LCD_W - 4;
    gfx_fill(x0, p->ytop, x0 + 1, p->ytop + p->h - 1, C_CORAL);
}
static int mem_rows(int *idx);
static void soft_labels(const char *lab[4]) {
    element_t *last = S.nel ? &S.el[S.nel - 1] : NULL;
    if (S.mode == MODE_GRAPH) { graph_soft_labels(lab); return; }
    if (S.mode == MODE_MEM) { int idx[CALC_NVARS + 1]; int n = mem_rows(idx); int sel = idx[S.mem_sel < n ? S.mem_sel : 0]; lab[0] = sel >= 0 ? "FREE" : ""; lab[1] = "COPY"; lab[2] = "USE"; lab[3] = "BACK"; return; }
    if (S.mode != MODE_NORMAL) { lab[0] = ""; lab[1] = ""; lab[2] = ""; lab[3] = "BACK"; return; }
    lab[0] = S.notice_var >= 0 ? "FREE" : (last && (last->type == EL_CALC || last->nsol) ? "FORM" : "");
    lab[1] = last && (last->type == EL_CALC || ((last->type == EL_SOLVED || last->type == EL_SYSTEM) && last->nsol)) ? "STO" : "";
    lab[2] = S.view < S.nel - 1 ? "HOME" : (S.nel > 1 ? "UP" : "");
    if (S.sys_on) lab[3] = "EXIT";
    else if (last && last->type == EL_UNSOLVED && !S.expr[0]) lab[3] = "SYSTEM";
    else if (S.expr[0]) lab[3] = "CLR";
    else if (last && (last->type == EL_SOLVED || last->type == EL_SYSTEM || last->type == EL_FUNC || last->type == EL_UNSOLVED)) lab[3] = "GRAPH";
    else lab[3] = "";
}
#define SLOT_W 53
static void draw_soft(void) {
    const char *lab[4]; soft_labels(lab);
    gfx_fill(0, Y_SOFT - 2, LCD_W - 1, LCD_H - 1, C_BG);
    for (int i = 0; i < 4; i++) {           // four function keys: slots 0..3 of the six-key row
        int x0 = 3 + i * SLOT_W, x1 = x0 + SLOT_W - 6;
        if (!lab[i][0]) { gfx_rrect(x0, Y_SOFT, x1, Y_SOFT + 22, 6, C_BG2, true); continue; }
        bool primary = (i == 3);
        gfx_rrect(x0, Y_SOFT, x1, Y_SOFT + 22, 6, primary ? C_CORAL : C_KEY, true);
        int tw = 8 * strlen(lab[i]); if (tw > SLOT_W - 8) tw = SLOT_W - 8;
        char t[8]; snprintf(t, sizeof t, "%.5s", lab[i]);
        gfx_text(x0 + (SLOT_W - 6 - 8 * strlen(t)) / 2, Y_SOFT + 4, t, C_INK, -1, 16, 1, 1);
    }
    // slot 4: hammer (tools), slot 5: three dots (menu) -- always available
    int hx = 3 + 4 * SLOT_W + 16, hy = Y_SOFT + 3; uint16_t ic = S.mode == MODE_TOOLS ? C_CORAL : C_DIM;
    gfx_fill(hx + 6, hy + 4, hx + 8, hy + 17, ic);            // handle
    gfx_fill(hx + 1, hy + 1, hx + 13, hy + 6, ic);            // head
    int dx = 3 + 5 * SLOT_W + 23; ic = S.mode == MODE_MENU ? C_CORAL : C_DIM;
    for (int k = 0; k < 3; k++) gfx_fill(dx, Y_SOFT + 3 + k * 7, dx + 2, Y_SOFT + 5 + k * 7, ic);
}
static void draw_menu(void) {
    gfx_fill(0, Y_TAPE0, LCD_W - 1, Y_SOFT - 3, C_BG);
    static const char *items[] = { "1  Programs", "2  TVM", "3  Graph", "4  Settings", "5  Tools", "6  About" };
    gfx_text(8, Y_TAPE0 + 4, "MENU", C_CORAL2, -1, 16, 1, 1);
    for (int i = 0; i < 6; i++) gfx_text(16, Y_TAPE0 + 26 + i * 18, items[i], C_TXT, -1, 16, 1, 1);
    if (graph_ncurves()) { char g[32]; snprintf(g, sizeof g, "(%d curve%s kept)", graph_ncurves(), graph_ncurves() > 1 ? "s" : ""); gfx_text(16 + 8 * 9, Y_TAPE0 + 26 + 2 * 18, g, C_DIM, -1, 16, 1, 1); }
    gfx_text(8, Y_SOFT - 22, "press a digit  |  <- back", C_DIM, -1, 16, 1, 1);
}
static void draw_tools(void) {
    gfx_fill(0, Y_TAPE0, LCD_W - 1, Y_SOFT - 3, C_BG);
    char l[40];
    gfx_text(8, Y_TAPE0 + 4, "TOOLS", C_CORAL2, -1, 16, 1, 1);
    snprintf(l, sizeof l, "1  Angle: %s", S.cs.deg ? "DEG" : "RAD"); gfx_text(16, Y_TAPE0 + 26, l, C_TXT, -1, 16, 1, 1);
    gfx_text(16, Y_TAPE0 + 44, "2  Trash bin", C_TXT, -1, 16, 1, 1);
    gfx_text(16, Y_TAPE0 + 62, "3  Free all variables", C_TXT, -1, 16, 1, 1);
    gfx_text(16, Y_TAPE0 + 80, "4  Clear tape", C_TXT, -1, 16, 1, 1);
    int nvar = 0; for (int i = 0; i < CALC_NVARS; i++) if (S.cs.defined[i]) nvar++;
    snprintf(l, sizeof l, "5  Memory (%d variables)", nvar); gfx_text(16, Y_TAPE0 + 98, l, C_TXT, -1, 16, 1, 1);
    gfx_text(8, Y_SOFT - 22, "press a digit  |  <- back", C_DIM, -1, 16, 1, 1);
}
static int mem_rows(int *idx) { int n = 0; idx[n++] = -1; for (int i = 0; i < CALC_NVARS; i++) if (S.cs.defined[i]) idx[n++] = i; return n; }
static void draw_mem(void) {
    gfx_fill(0, Y_TAPE0, LCD_W - 1, Y_SOFT - 3, C_BG);
    gfx_text(8, Y_TAPE0 + 4, "MEMORY", C_CORAL2, -1, 16, 1, 1);
    gfx_text(8 + 8 * 8, Y_TAPE0 + 4, "arrows select   STO overwrites", C_DIM, -1, 16, 1, 1);
    int idx[CALC_NVARS + 1]; int n = mem_rows(idx); if (S.mem_sel >= n) S.mem_sel = n - 1; if (S.mem_sel < 0) S.mem_sel = 0;
    int y = Y_TAPE0 + 28, x = 12;
    for (int r = 0; r < n && r < 14; r++) {
        char v[24], l[40]; double val = idx[r] < 0 ? S.cs.ans : S.cs.vars[idx[r]]; calc_format(val, v, sizeof v);
        if (idx[r] < 0) snprintf(l, sizeof l, "Ans = %.12s", v); else snprintf(l, sizeof l, "%c = %.12s", calc_var_char(idx[r]), v);
        if (r == S.mem_sel) gfx_rrect(x - 6, y - 2, x + 146, y + 18, 4, C_BG2, true);
        pretty_draw(l, x, y + 15, 16, r == S.mem_sel ? C_CORAL2 : C_TXT, NULL, 0, LCD_W);
        y += 21; if (y > Y_SOFT - 30) { y = Y_TAPE0 + 28; x += 160; }
    }
    if (n > 14) { char t[16]; snprintf(t, sizeof t, "+%d more", n - 14); gfx_text(LCD_W - 8 - 8 * strlen(t), Y_SOFT - 20, t, C_DIM, -1, 16, 1, 1); }
    if (n == 1) gfx_text(12, Y_TAPE0 + 56, "no variables yet: STO after a result", C_DIM, -1, 16, 1, 1);
}
static void draw_bin(void) {
    gfx_fill(0, Y_TAPE0, LCD_W - 1, Y_SOFT - 3, C_BG);
    gfx_text(8, Y_TAPE0 + 4, "TRASH BIN  (digit restores)", C_CORAL2, -1, 16, 1, 1);
    if (S.bin_n == 0) gfx_text(16, Y_TAPE0 + 30, "empty", C_DIM, -1, 16, 1, 1);
    for (int i = 0; i < S.bin_n; i++) { char l[40]; snprintf(l, sizeof l, "%d  %.34s", i + 1, S.bin[i]); gfx_text(16, Y_TAPE0 + 26 + i * 18, l, C_TXT, -1, 16, 1, 1); }
}
static void update_notice(void) {
    S.notice_var = -1; uint32_t undef; uint32_t used = calc_vars_used(&S.cs, S.expr, &undef);
    for (int i = CALC_NVARS - 1; i >= 0; i--) if ((used & ~undef) & (1u << i) && !calc_var_reserved(i)) { S.notice_var = i; break; }
}
static void draw_graph_input(void) {
    const char *prompt; if (!graph_wants_text(&prompt)) return;
    gfx_fill(0, 176, LCD_W - 1, 213, C_BG2); gfx_fill(0, 176, LCD_W - 1, 177, C_CORAL);
    gfx_text(6, 190, prompt, C_CORAL2, -1, 16, 1, 1);
    int x0 = 6 + 8 * strlen(prompt) + 8;
    if (!S.expr[0]) { gfx_fill(x0, 206, x0 + 11, 208, C_CORAL); return; }
    int h; int w = pretty_measure(S.expr, 24, &h);
    pretty_draw(S.expr, 0, 0, 24, C_TXT, S.cpos, 1, 0);
    int cx = S.cpos[S.cur].x, off = 0; if (x0 + cx > LCD_W - 24) off = x0 + cx - (LCD_W - 24); if (x0 + w <= LCD_W - 8) off = 0;
    pretty_draw(S.expr, x0 - off, 206, 24, C_TXT, S.cpos, x0 - 2, LCD_W - 2);
    cpos_t *p = &S.cpos[S.cur]; int cxx = p->x; if (cxx < x0 - 2) cxx = x0 - 2; if (cxx > LCD_W - 4) cxx = LCD_W - 4;
    gfx_fill(cxx, p->ytop, cxx + 1, p->ytop + p->h - 1, C_CORAL);
}
static void redraw(void) {
    if (S.mode == MODE_GRAPH) { graph_draw(); draw_graph_input(); if (S.overlay_until && now_ms() < S.overlay_until) draw_overlay(); return; }
    update_notice(); draw_top();
    if (S.mode == MODE_MENU) draw_menu(); else if (S.mode == MODE_BIN) draw_bin(); else if (S.mode == MODE_MEM) draw_mem(); else if (S.mode == MODE_TOOLS) draw_tools(); else { draw_tape(); draw_input(); }
    draw_soft();
    if (S.overlay_until && now_ms() < S.overlay_until) draw_overlay();
}

// ---------------- editing ----------------
static void insert(const char *t) { int n = strlen(t), len = strlen(S.expr); if (len + n >= EXPR_MAX) return; memmove(S.expr + S.cur + n, S.expr + S.cur, len - S.cur + 1); memcpy(S.expr + S.cur, t, n); S.cur += n; }
static void backspace(void) {
    if (S.cur == 0) return;
    static const char *toks[] = { "asin(", "acos(", "atan(", "sqrt(", "root(", "sin(", "cos(", "tan(", "log(", "ln(", "Ans", "pi" };
    int n = 1;
    for (unsigned i = 0; i < sizeof toks / sizeof toks[0]; i++) { int l = strlen(toks[i]); if (S.cur >= l && !strncmp(S.expr + S.cur - l, toks[i], l)) { n = l; break; } }
    int len = strlen(S.expr); memmove(S.expr + S.cur - n, S.expr + S.cur, len - S.cur + 1); S.cur -= n;
}
static void bin_push(const char *t) { if (!t[0]) return; if (S.bin_n == 6) { memmove(S.bin + 1, S.bin, sizeof S.bin[0] * 5); S.bin_n--; } else memmove(S.bin + 1, S.bin, sizeof S.bin[0] * S.bin_n); snprintf(S.bin[0], EXPR_MAX, "%s", t); S.bin_n++; }
static void clear_input(void) { S.expr[0] = 0; S.cur = 0; S.just_done = false; }
static void move_cursor(int d) { int len = strlen(S.expr); S.cur += d; if (S.cur < 0) S.cur = 0; if (S.cur > len) S.cur = len; }

// ---------------- evaluation ----------------
static void sys_try_solve(void) {
    element_t *e = &S.el[S.sys_el]; const char *eqs[6]; for (int i = 0; i < S.sys_n; i++) eqs[i] = S.sys_eq[i];
    uint32_t mask = 0; for (int i = 0; i < S.sys_n; i++) { uint32_t u; calc_vars_used(&S.cs, S.sys_eq[i], &u); mask |= u; }
    e->unknowns = mask; e->neq = S.sys_n; e->nsol = 0;
    for (int i = 0; i < S.sys_n && i < 4; i++) snprintf(e->eqs[i], EXPR_MAX, "%s", S.sys_eq[i]);
    if (S.sys_n >= __builtin_popcount(mask) && mask) {
        double sols[3][3]; int k = calc_solve(&S.cs, eqs, S.sys_n, mask, sols, 3);
        if (k > 0) { e->nsol = k; memcpy(e->sols, sols, sizeof sols); flash("solved: b STO saves, d EXIT"); }
        else if (k == CALC_SOLVE_UNDER) flash("dependent equations: add another");
        else if (k == CALC_SOLVE_TOOMANY) flash("max 3 unknowns");
        else flash("no real solution found");
    }
    el_build(e);
}
static bool func_form(const char *expr, const char *eq, char *dep, char *rhs) {   // "L = f(x)" with L a free letter other than x
    int xi = calc_var_index('x');
    const char *sides[2] = { expr, eq + 1 }; int lens[2] = { (int)(eq - expr), (int)strlen(eq + 1) };
    for (int k = 0; k < 2; k++) {
        if (lens[k] != 1 || !isalpha((unsigned char)sides[k][0])) continue;
        int li = calc_var_index(sides[k][0]); if (li < 0 || li == xi || calc_var_reserved(li) || S.cs.defined[li]) continue;
        char other[EXPR_MAX]; snprintf(other, EXPR_MAX, "%.*s", lens[1 - k], sides[1 - k]);
        uint32_t u; calc_vars_used(&S.cs, other, &u);
        if (u == (1u << xi)) { *dep = tolower((unsigned char)sides[k][0]); strcpy(rhs, other); return true; }
    }
    return false;
}
static void submit(void) {
    if (!S.expr[0]) return;
    const char *eq = strchr(S.expr, '=');
    if (eq && eq[1] == 0) { char *m = strchr(S.expr, '='); *m = 0; eq = NULL; }   // "expr=" -> plain evaluation
    uint32_t undef; calc_vars_used(&S.cs, S.expr, &undef);
    if (eq) {
        if (!undef) {   // no unknowns: check the statement
            double a, b; int ep; char lhs[EXPR_MAX]; snprintf(lhs, sizeof lhs, "%.*s", (int)(eq - S.expr), S.expr);
            calc_err_t r1 = calc_eval(&S.cs, lhs, &a, &ep), r2 = calc_eval(&S.cs, eq + 1, &b, &ep);
            element_t *e = el_new(EL_CALC, S.expr);
            if (r1 || r2) { e->type = EL_ERROR; snprintf(e->lines[1].text, 40, "cannot evaluate"); }
            else {
                e->type = EL_ERROR; bool ok = fabs(a - b) <= 1e-9 * fmax(1, fabs(a));
                uint32_t used = calc_vars_used(&S.cs, S.expr, NULL); int sv = -1; for (int i = 0; i < CALC_NVARS; i++) if ((used & (1u << i)) && !calc_var_reserved(i)) sv = i;
                if (!ok && sv >= 0) { char vv[20]; calc_format(S.cs.vars[sv], vv, sizeof vv); snprintf(e->lines[1].text, 40, "false (%c = %s is stored)", calc_var_char(sv), vv); }
                else snprintf(e->lines[1].text, 40, ok ? "true" : "false");
                e->lines[1].color = C_TXT; }
            el_build(e); if (!(r1 || r2)) e->lines[1].color = C_TXT;
        } else if (!S.sys_on && __builtin_popcount(undef) == 2 && func_form(S.expr, eq, &(char){0}, (char[EXPR_MAX]){0})) {
            char dep, rhs[EXPR_MAX]; func_form(S.expr, eq, &dep, rhs);
            element_t *e = el_new(EL_FUNC, rhs); e->dep = dep; el_build(e);
        } else if (S.sys_on) {
            if (S.sys_n < 6) { snprintf(S.sys_eq[S.sys_n++], EXPR_MAX, "%s", S.expr); sys_try_solve(); S.view = S.nel - 1; }
        } else {
            const char *eqs[1] = { S.expr }; double sols[3][3];
            int k = calc_solve(&S.cs, eqs, 1, undef, sols, 3);
            element_t *e = el_new(k > 0 ? EL_SOLVED : EL_UNSOLVED, S.expr); e->unknowns = undef;
            if (k > 0) { e->nsol = k; memcpy(e->sols, sols, sizeof sols); }
            else if (k == 0) { e->type = EL_ERROR; snprintf(e->lines[1].text, 40, "no real solution"); }
            else if (k == CALC_SOLVE_TOOMANY) { e->type = EL_ERROR; snprintf(e->lines[1].text, 40, "max 3 unknowns"); }
            el_build(e);
        }
    } else {
        double v; int ep; calc_err_t r = calc_eval(&S.cs, S.expr, &v, &ep);
        if (r == CALC_UNDEF && undef == (1u << calc_var_index('x'))) { element_t *e = el_new(EL_FUNC, S.expr); el_build(e); clear_input(); S.just_done = true; return; }
        element_t *e = el_new(r == CALC_OK ? EL_CALC : EL_ERROR, S.expr);
        if (r == CALC_OK) { e->value = v; S.cs.ans = v; }
        else if (r == CALC_UNDEF) { char t[40]; snprintf(t, sizeof t, "%c has no value (use = for equations)", S.expr[ep]); snprintf(e->lines[1].text, 40, "%s", t); }
        else snprintf(e->lines[1].text, 40, r == CALC_MATH ? "math error" : r == CALC_PAREN ? "paren error" : r == CALC_COMPLEX ? "i: complex not supported" : "syntax error");
        el_build(e);
        printf("CALC %s -> %s\n", S.expr, e->lines[e->nlines - 1].text);
    }
    clear_input(); S.just_done = true;
}
static void before_typing(bool operator_key) { if (S.just_done) { S.just_done = false; if (operator_key && S.nel && S.el[S.nel - 1].type == EL_CALC) insert("Ans"); } }
static void store_solution(element_t *e) {
    int c = 0; for (int i = 0; i < CALC_NVARS; i++) if (e->unknowns & (1u << i)) { S.cs.vars[i] = e->sols[0][c++]; S.cs.defined[i] = true; }
    char b[40]; unknown_list(e->unknowns, b, sizeof b, " "); for (char *p = b; *p; p++) if (*p == '?') *p = 'v';
    flash("stored first solution into variables");
}
static void store_to(int idx) {
    if (calc_var_reserved(idx)) { flash("e and i are constants"); return; }
    element_t *last = S.nel ? &S.el[S.nel - 1] : NULL; double v = S.cs.ans;
    if (last && last->type == EL_CALC) v = last->value;
    S.cs.vars[idx] = v; S.cs.defined[idx] = true;
    char b[32], t[40]; calc_format(v, b, sizeof b); snprintf(t, sizeof t, "%c = %s stored", calc_var_char(idx), b); flash(t);
}

static void open_graph_from(element_t *e) {
    graph_clear(); int xi = calc_var_index('x');
    uint32_t others = e->unknowns & ~(1u << xi); int v = others ? __builtin_ctz(others) : calc_var_index('y');
    const char *eq = strchr(e->input, '=');
    if (e->type == EL_FUNC) graph_add(e->input, CURVE_FUNC, v);
    else if (e->type == EL_SYSTEM) {
        for (int i = 0; i < e->neq && i < 4; i++) graph_add(e->eqs[i], CURVE_IMPLICIT, v);
    } else if (eq && !others) {   // one unknown x: plot both sides, mark solutions on the left side
        char lhs[EXPR_MAX]; snprintf(lhs, sizeof lhs, "%.*s", (int)(eq - e->input), e->input);
        graph_add(lhs, CURVE_FUNC, v); graph_add(eq + 1, CURVE_FUNC, v);
        for (int s = 0; s < e->nsol; s++) { bool sd = S.cs.defined[xi]; double sv = S.cs.vars[xi]; S.cs.defined[xi] = true; S.cs.vars[xi] = e->sols[s][0]; double y; int ep; if (calc_eval(&S.cs, lhs, &y, &ep) == CALC_OK) graph_mark(e->sols[s][0], y); S.cs.defined[xi] = sd; S.cs.vars[xi] = sv; }
    } else if (eq) graph_add(e->input, CURVE_IMPLICIT, v);
    if (e->type != EL_FUNC && others && (e->type == EL_SOLVED || e->type == EL_SYSTEM)) {
        // mark solutions: unknown order is ascending index; x is 23
        int idx[3], n = 0; for (int i = 0; i < CALC_NVARS && n < 3; i++) if (e->unknowns & (1u << i)) idx[n++] = i;
        int px_i = -1, pv_i = -1; for (int k = 0; k < n; k++) { if (idx[k] == xi) px_i = k; if (idx[k] == v) pv_i = k; }
        if (px_i >= 0 && pv_i >= 0) for (int s = 0; s < e->nsol; s++) graph_mark(e->sols[s][px_i], e->sols[s][pv_i]);
    }
    S.mode = MODE_GRAPH; graph_open(); S.slider_last = -1;
}
static void soft(int i) {
    const char *lab[4]; soft_labels(lab); const char *l = lab[i];
    element_t *last = S.nel ? &S.el[S.nel - 1] : NULL;
    if (!strcmp(l, "FREE")) { S.cs.defined[S.notice_var] = false; flash("variable freed"); }
    else if (!strcmp(l, "FORM") && last) { last->form = (last->form + 1) % FORM_COUNT; el_build(last); }
    else if (!strcmp(l, "STO") && last) { if (last->type == EL_CALC) S.sto = true; else store_solution(last); }
    else if (!strcmp(l, "UP")) { if (S.view > 0) S.view--; }
    else if (!strcmp(l, "CLR")) { bin_push(S.expr); clear_input(); }
    else if (!strcmp(l, "HOME")) S.view = S.nel - 1;
    else if (!strcmp(l, "SYSTEM") && last) {
        S.sys_on = true; S.sys_n = 0; snprintf(S.sys_eq[S.sys_n++], EXPR_MAX, "%s", last->input);
        last->type = EL_SYSTEM; S.sys_el = S.nel - 1; sys_try_solve(); flash("system mode: type more equations");
    }
    else if (!strcmp(l, "EXIT")) { S.sys_on = false; S.sys_el = -1; }
    else if (!strcmp(l, "GRAPH") && last) open_graph_from(last);
    else if (!strcmp(l, "BACK")) S.mode = MODE_NORMAL;
}
static void menu_pick(int d) {
    switch (d) {
        case 1: overlay("Programs: not implemented yet"); S.mode = MODE_NORMAL; return;
        case 2: overlay("TVM: not implemented yet"); S.mode = MODE_NORMAL; return;
        case 3: S.mode = MODE_GRAPH; graph_open(); S.slider_last = -1; return;
        case 4: overlay("Settings: see Tools for now"); S.mode = MODE_NORMAL; return;
        case 5: S.mode = MODE_TOOLS; return;
        case 6: overlay("calc_ai prototype 0.1"); S.mode = MODE_NORMAL; return;
    }
}
static void tools_pick(int d) {
    switch (d) {
        case 1: S.cs.deg = !S.cs.deg; break;
        case 2: S.mode = MODE_BIN; return;
        case 3: for (int i = 0; i < CALC_NVARS; i++) S.cs.defined[i] = false; S.mode = MODE_NORMAL; flash("all variables freed"); return;
        case 4: S.nel = 0; S.view = -1; S.sys_on = false; S.sys_el = -1; S.mode = MODE_NORMAL; flash("tape cleared"); return;
        case 5: S.mode = MODE_MEM; S.mem_sel = 0; return;
    }
}

static void handle_key(int code) {
    const keydef_t *k = &KEYS[code];
    bool shift = S.shift; S.shift = false;
    printf("KEY r%d c%d %s%s%s\n", code / 6, code % 6, k->name, shift ? " +shift" : "", S.alpha ? " +alpha" : "");
    S.last_was_xt = false;
    if (S.mode == MODE_GRAPH) {
        const char *prompt; bool exitg = false;
        if (graph_wants_text(&prompt)) {
            if (k->kind == K_ENTER || k->kind == K_EQ) { graph_submit_text(S.expr); clear_input(); redraw(); return; }
            if (k->kind == K_BACK && !S.expr[0]) { graph_cancel_text(); redraw(); return; }
            if (k->kind == K_SOFT && code == 3) { graph_cancel_text(); clear_input(); redraw(); return; }
            if (k->kind == K_LEFT) { move_cursor(-1); draw_graph_input(); return; }
            if (k->kind == K_RIGHT) { move_cursor(1); draw_graph_input(); return; }
            if (k->kind == K_TOOLS || k->kind == K_MENU || k->kind == K_SOFT) return;
            // fall through to normal editing below (chars, tokens, shift, alpha, backspace)
        } else {
            int gk = -1, digit = 0;
            switch (k->kind) {
                case K_LEFT: gk = GK_LEFT; break; case K_RIGHT: gk = GK_RIGHT; break; case K_BACK: gk = GK_BACK; break;
                case K_ENTER: case K_EQ: gk = GK_ENTER; break; case K_TOOLS: gk = GK_TOOLS; break; case K_MENU: gk = GK_MENU; break;
                case K_SOFT: gk = GK_SOFT0 + code; break;
                case K_CHAR: if (isdigit((unsigned char)k->ins[0])) { gk = GK_DIGIT; digit = k->ins[0] - '0'; } break;
                case K_SHIFT: S.shift = !shift; return;
                default: break;
            }
            if (gk >= 0 && graph_key(gk, digit, shift, &exitg)) { if (exitg) { S.mode = MODE_NORMAL; clear_input(); } redraw(); return; }
            if (k->kind == K_MENU) { S.mode = MODE_MENU; redraw(); return; }
            return;
        }
    }
    if (S.mode == MODE_MEM) {
        int idx[CALC_NVARS + 1]; int n = mem_rows(idx); if (S.mem_sel >= n) S.mem_sel = n - 1; if (S.mem_sel < 0) S.mem_sel = 0;
        int sel = idx[S.mem_sel];
        switch (k->kind) {
            case K_LEFT: if (S.mem_sel > 0) S.mem_sel--; break;
            case K_RIGHT: if (S.mem_sel < n - 1) S.mem_sel++; break;
            case K_SHIFT: S.shift = !shift; return;
            case K_STORE: if (sel < 0) flash("Ans is set by every result"); else store_to(sel); break;
            case K_SOFT:
                if (code == 0) { if (sel >= 0) { S.cs.defined[sel] = false; flash("variable freed"); if (S.mem_sel > 0) S.mem_sel--; } break; }
                if (code == 1) { calc_format(sel < 0 ? S.cs.ans : S.cs.vars[sel], S.clip, EXPR_MAX); char m[40]; snprintf(m, sizeof m, "copied %s: shift ln pastes", S.clip); flash(m); break; }
                if (code == 2) { before_typing(false); if (sel < 0) insert("Ans"); else { char t[2] = { (char)calc_var_char(sel), 0 }; insert(t); } }
                S.mode = MODE_NORMAL; break;
            case K_EQ: case K_ENTER: before_typing(false); if (sel < 0) insert("Ans"); else { char t[2] = { (char)calc_var_char(sel), 0 }; insert(t); } S.mode = MODE_NORMAL; break;
            case K_BACK: case K_TOOLS: S.mode = MODE_NORMAL; break;
            case K_MENU: S.mode = MODE_MENU; break;
            default: break;
        }
        redraw(); return;
    }
    if (S.mode != MODE_NORMAL && S.mode != MODE_GRAPH) {
        if (k->kind == K_CHAR && isdigit((unsigned char)k->ins[0])) {
            int d = k->ins[0] - '0';
            if (S.mode == MODE_MENU) menu_pick(d);
            else if (S.mode == MODE_TOOLS) tools_pick(d);
            else if (d >= 1 && d <= S.bin_n) { snprintf(S.expr, EXPR_MAX, "%s", S.bin[d - 1]); S.cur = strlen(S.expr); S.mode = MODE_NORMAL; }
        } else if (k->kind == K_BACK || (k->kind == K_SOFT && code == 3)) S.mode = MODE_NORMAL;
        else if (k->kind == K_MENU) S.mode = S.mode == MODE_MENU ? MODE_NORMAL : MODE_MENU;
        else if (k->kind == K_TOOLS) S.mode = S.mode == MODE_TOOLS ? MODE_NORMAL : MODE_TOOLS;
        redraw(); return;
    }
    if (S.sto) {
        S.sto = false;
        if (k->alpha && k->kind != K_SHIFT) { store_to(calc_var_index(k->alpha)); redraw(); return; }
        if (k->kind == K_EQ || k->kind == K_ENTER || k->kind == K_STORE) { store_to(calc_var_index('m')); redraw(); return; }
    }
    if (S.alpha && k->alpha && k->kind != K_SHIFT) { before_typing(false); char t[2] = { k->alpha, 0 }; insert(t); redraw(); return; }
    switch (k->kind) {
        case K_CHAR: {
            const char *t = (shift && k->shift_ins) ? k->shift_ins : k->ins;
            bool op = strchr("+-\xd7\xf7/^)\xb2", (unsigned char)t[0]) != NULL;
            before_typing(op); insert(t); break; }
        case K_TOKEN: {
            const char *t = (shift && k->shift_ins) ? k->shift_ins : k->ins;
            if (t[0] == 1) {   // COPY: the entry line, else the input of the element in view
                const char *src = S.expr[0] ? S.expr : (S.view >= 0 && S.view < S.nel ? S.el[S.view].input : "");
                if (!src[0]) flash("nothing to copy"); else { snprintf(S.clip, EXPR_MAX, "%s", src); char m[40]; snprintf(m, sizeof m, "copied: %.26s", S.clip); flash(m); }
                break; }
            if (t[0] == 2) { if (!S.clip[0]) flash("clipboard empty: shift log copies"); else { before_typing(false); insert(S.clip); } break; }
            before_typing(false); insert(t); break; }
        case K_SHIFT: S.shift = !shift; break;
        case K_ALPHA: S.alpha = !S.alpha; break;
        case K_STORE: if (shift) { S.mode = MODE_MEM; S.mem_sel = 0; } else if (S.nel) S.sto = true; else flash("nothing to store yet"); break;
        case K_EQ: {
            uint32_t undef; uint32_t used = calc_vars_used(&S.cs, S.expr, &undef);
            for (int i = 0; i < CALC_NVARS; i++) if (calc_var_reserved(i)) used &= ~(1u << i);
            if (S.expr[0] && used && !strchr(S.expr, '=')) { insert("="); flash("equation: type the right side (= again evaluates)"); break; }
            submit(); break; }
        case K_ENTER: submit(); break;
        case K_BACK:
            if (!S.expr[0]) { if (S.sys_on) { S.sys_on = false; S.sys_el = -1; } else if (S.view < S.nel - 1) S.view = S.nel - 1; }
            else { S.just_done = false; backspace(); }
            break;
        case K_TOOLS: S.mode = MODE_TOOLS; break;
        case K_MENU: S.mode = MODE_MENU; break;
        case K_LEFT:  if (shift) { if (S.view > 0) S.view--; } else move_cursor(-1); break;
        case K_RIGHT: if (shift) { if (S.view < S.nel - 1) S.view++; } else move_cursor(+1); break;
        case K_SOFT: soft(code); break;
        default: break;
    }
    if (S.mode == MODE_GRAPH) { draw_graph_input(); return; }
    redraw();
}

static void xt_press(void) {   // rightmost touch pad: x -> t -> theta by press count
    static const char *cyc[] = { "x", "t", "\xe8" };
    uint32_t t = now_ms();
    if (S.last_was_xt && t - S.xt_t < 1500 && S.cur > 0) { S.cur--; memmove(S.expr + S.cur, S.expr + S.cur + 1, strlen(S.expr) - S.cur); S.xt_cycle = (S.xt_cycle + 1) % 3; }
    else { before_typing(false); S.xt_cycle = 0; }
    insert(cyc[S.xt_cycle]); S.xt_t = t; S.last_was_xt = true;
}
// ---------------- touch strip ----------------
static const int SLIDER[6] = {2, 1, 0, 8, 7, 6};      // slider pads left -> right on the PCB; P5 (far right) = x t theta
static void handle_touch(uint16_t mask, uint16_t prev) {
    uint16_t pressed = mask & ~prev; bool changed = false;
    if (S.mode == MODE_GRAPH) {
        if (graph_wants_text(NULL)) { if (pressed & (1 << 5)) { xt_press(); draw_graph_input(); } return; }
        graph_touch(mask, prev); return;
    }
    if (S.mode == MODE_MEM) { if (pressed & (1 << 3)) { if (S.mem_sel > 0) S.mem_sel--; redraw(); } if (pressed & (1 << 4)) { S.mem_sel++; redraw(); } return; }
    if (pressed & (1 << 3)) { if (S.mode == MODE_NORMAL && S.view > 0) S.view--; changed = true; }
    if (pressed & (1 << 4)) { if (S.mode == MODE_NORMAL && S.view < S.nel - 1) S.view++; changed = true; }
    if (pressed & (1 << 5)) { if (S.mode == MODE_NORMAL) { xt_press(); redraw(); } return; }
    // slider: relative movement while the finger is down; a tap on an end pad moves one step; holding an end pad repeats
    int idx = -1; for (int i = 0; i < 6; i++) if (mask & (1 << SLIDER[i])) { idx = i; break; }
    uint32_t now = now_ms();
    if (idx >= 0 && S.slider_last < 0) {                    // touch start
        S.slider_last = idx; S.slider_hold_t = now; S.slider_rep_t = now; S.slider_moved = false;
    } else if (idx >= 0) {                                   // finger still down
        if (idx != S.slider_last) { move_cursor(idx - S.slider_last); S.slider_last = idx; S.slider_moved = true; changed = true; }
        else if ((idx == 0 || idx == 5) && now - S.slider_hold_t > 400 && now - S.slider_rep_t > 120) { move_cursor(idx == 0 ? -1 : 1); S.slider_rep_t = now; S.slider_moved = true; changed = true; }
    } else if (S.slider_last >= 0) {                         // release
        if (!S.slider_moved && now - S.slider_hold_t < 400) { if (S.slider_last == 0) { move_cursor(-1); changed = true; } else if (S.slider_last == 5) { move_cursor(1); changed = true; } }
        S.slider_last = -1;
    }
    if (changed && S.mode == MODE_NORMAL) { draw_tape(); draw_input(); draw_soft(); }
}

// ---------------- public ----------------
void app_start(void) {
    if (!lcd_ready && !lcd_init(true)) { printf("ERR lcd init\n"); return; }
    memset(&S, 0, sizeof S); calc_init(&S.cs); S.view = -1; S.sys_el = -1; S.notice_var = -1; S.slider_last = -1; graph_init(&S.cs);
    for (int i = 0; i < 7; i++) pin_in(ROW_PIN[i], false);
    for (int j = 0; j < 6; j++) pin_in(COL_PIN[j], true);
    gfx_begin(); gfx_fill(0, 0, LCD_W - 1, LCD_H - 1, C_BG); redraw(); gfx_end(); S.running = true;
}
void app_stop(void) { S.running = false; }
bool app_running(void) { return S.running; }
const char *app_expr(void) { return S.expr; }
void app_dump(void) {
    printf("TAPE nel=%d view=%d sys_on=%d sys_n=%d mode=%d\n", S.nel, S.view, S.sys_on, S.sys_n, S.mode);
    for (int i = 0; i < S.nel; i++) { element_t *e = &S.el[i]; printf(" [%d] type=%d in='%s' unk=%06lx nsol=%d neq=%d\n", i, e->type, e->input, (unsigned long)e->unknowns, e->nsol, e->neq);
        for (int k = 0; k < e->nlines; k++) printf("      %s'%s'\n", e->lines[k].right ? "  R " : "  L ", e->lines[k].text);
        for (int s = 0; s < e->nsol; s++) printf("      sol%d: %g %g %g\n", s, e->sols[s][0], e->sols[s][1], e->sols[s][2]); }
    printf(" VARS:"); for (int i = 0; i < CALC_NVARS; i++) if (S.cs.defined[i]) printf(" %s=%g", i == VAR_TAU ? "tau" : i == VAR_THETA ? "theta" : (char[]){(char)('a' + i), 0}, S.cs.vars[i]); printf("  ans=%g\n", S.cs.ans);
    for (int i = 0; i < S.sys_n; i++) printf(" SYSEQ %d: '%s'\n", i, S.sys_eq[i]);
}
void app_inject_key(int row, int col) { if (S.running && row >= 0 && row < 7 && col >= 0 && col < 6) { gfx_begin(); handle_key(KEY(row, col)); gfx_end(); } }
void app_poll(void) {
    if (!S.running) return;
    static absolute_time_t next_scan, next_touch; uint32_t t = now_ms();
    if (S.overlay_until && t > S.overlay_until) { S.overlay_until = 0; gfx_begin(); redraw(); gfx_end(); }
    if (S.flash[0] && t > S.flash_until) { S.flash[0] = 0; gfx_begin(); draw_top(); gfx_end(); }
    if (time_reached(next_scan)) {
        next_scan = make_timeout_time_ms(5);
        uint64_t m = scan_all();
        S.keys_prev[S.scan_idx] = m; S.scan_idx = (S.scan_idx + 1) % 3;
        if (S.keys_prev[0] == S.keys_prev[1] && S.keys_prev[1] == S.keys_prev[2]) {
            uint64_t pressed = m & ~S.keys_down; S.keys_down = m;
            for (int k = 0; k < NKEYS && pressed; k++) if (pressed & (1ull << k)) { gfx_begin(); handle_key(k); gfx_end(); pressed &= ~(1ull << k); if (k == KEY(3, 5)) { S.back_down_t = now_ms(); S.back_long_done = false; } }
            if ((m & (1ull << KEY(3, 5))) && !S.back_long_done && now_ms() - S.back_down_t > 650) { S.back_long_done = true; if (S.expr[0]) { bin_push(S.expr); clear_input(); gfx_begin(); redraw(); gfx_end(); } }
        }
    }
    if (time_reached(next_touch)) {
        next_touch = make_timeout_time_ms(20);
        uint16_t mask, samp; uint8_t cs;
        if (touch_read(&mask, &cs, &samp, NULL)) {
            uint16_t prev = S.touch_mask; if (mask != prev) printf("TOUCH %03X\n", mask);
            S.touch_mask = mask; if (mask || prev) { gfx_begin(); handle_touch(mask, prev); gfx_end(); }
        }
    }
}
