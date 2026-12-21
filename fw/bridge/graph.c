#include "graph.h"
#include "board.h"
#include "pretty.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"

#define PX0 0
#define PX1 (LCD_W - 1)
#define PY0 22
#define PY1 212
#define PW  (PX1 - PX0 + 1)
#define PH  (PY1 - PY0 + 1)
#define NCURVES 4
#define NFEAT 24
#define EXPR_MAX 120

#define C_BG     rgb565(38, 38, 38)
#define C_BG2    rgb565(52, 52, 52)
#define C_GRID   rgb565(62, 62, 62)
#define C_AXIS   rgb565(150, 150, 150)
#define C_TXT    rgb565(236, 236, 236)
#define C_DIM    rgb565(150, 150, 150)
#define C_CORAL  rgb565(216, 101, 75)
#define C_INK    rgb565(28, 28, 28)
#define C_KEY    rgb565(218, 218, 218)

static uint16_t ccol(int i) { switch (i & 3) { case 0: return rgb565(216, 101, 75); case 1: return rgb565(236, 236, 236); case 2: return rgb565(110, 190, 230); default: return rgb565(190, 220, 110); } }

typedef struct { char expr[EXPR_MAX]; int kind; int vvar; bool visible; } curve_t;
typedef struct { uint8_t type; uint8_t curve; double x, y; } feat_t;
enum { F_ZERO, F_MAX, F_MIN, F_YINT, F_ISECT, F_SOL };
enum { SUB_NONE, SUB_TRACE, SUB_FEAT, SUB_TOOLS, SUB_TEXT, SUB_INT_A, SUB_INT_B };

static struct {
    calc_state_t *cs;
    curve_t cv[NCURVES]; int n;
    feat_t marks[8]; int nmarks;
    double xmin, xmax, ymin, ymax;
    int sub; int prev_sub;
    int tcurve; double tx; bool have_t;
    feat_t feats[NFEAT]; int nfeat, fsel;
    int text_kind; int text_step; double win_tmp[4]; char prompt[40];
    double ia, ib; bool have_int; double int_val;
    int slider_last; bool slider_moved; uint32_t slider_t0, slider_rep;
    bool dirty_all;
} G;

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

// ---------------- evaluation helpers ----------------
static bool set_var(int idx, double v, bool *saved_def, double *saved_val) { if (idx < 0) return false; *saved_def = G.cs->defined[idx]; *saved_val = G.cs->vars[idx]; G.cs->defined[idx] = true; G.cs->vars[idx] = v; return true; }
static void restore_var(int idx, bool sd, double sv) { if (idx < 0) return; G.cs->defined[idx] = sd; G.cs->vars[idx] = sv; }
static int XI(void) { return calc_var_index('x'); }

static bool feval(const curve_t *c, double x, double *y) {          // y = f(x) for FUNC (or lhs for equation side handled by caller)
    bool sd; double sv; set_var(XI(), x, &sd, &sv);
    int ep; calc_err_t r = calc_eval(G.cs, c->expr, y, &ep);
    restore_var(XI(), sd, sv);
    return r == CALC_OK && isfinite(*y);
}
static bool Feval(const curve_t *c, double x, double v, double *F) {  // implicit: lhs - rhs
    bool sdx, sdv; double svx, svv; set_var(XI(), x, &sdx, &svx); set_var(c->vvar, v, &sdv, &svv);
    const char *m = strchr(c->expr, '='); char lhs[EXPR_MAX]; double a, b; int ep; bool ok = false;
    if (m) { snprintf(lhs, sizeof lhs, "%.*s", (int)(m - c->expr), c->expr); ok = calc_eval(G.cs, lhs, &a, &ep) == CALC_OK && calc_eval(G.cs, m + 1, &b, &ep) == CALC_OK; if (ok) *F = a - b; }
    restore_var(c->vvar, sdv, svv); restore_var(XI(), sdx, svx);
    return ok && isfinite(*F);
}
static double deriv(const curve_t *c, double x) { double h = 1e-5 * fmax(1.0, fabs(x)), a, b; if (!feval(c, x + h, &a) || !feval(c, x - h, &b)) return NAN; return (a - b) / (2 * h); }
static double integral(const curve_t *c, double a, double b) {
    int n = 400; double h = (b - a) / n, s = 0, y;
    for (int i = 0; i <= n; i++) { if (!feval(c, a + i * h, &y)) return NAN; s += y * (i == 0 || i == n ? 1 : (i & 1) ? 4 : 2); }
    return s * h / 3;
}

// ---------------- mapping ----------------
static int px(double x) { return PX0 + (int)lrint((x - G.xmin) / (G.xmax - G.xmin) * (PW - 1)); }
static int py(double y) { return PY1 - (int)lrint((y - G.ymin) / (G.ymax - G.ymin) * (PH - 1)); }
static double xat(int p) { return G.xmin + (double)(p - PX0) / (PW - 1) * (G.xmax - G.xmin); }
static bool clip_line(int *x0, int *y0, int *x1, int *y1) {   // Liang-Barsky to plot rect
    double t0 = 0, t1 = 1, dx = *x1 - *x0, dy = *y1 - *y0;
    double p[4] = { -dx, dx, -dy, dy }, q[4] = { *x0 - PX0, PX1 - *x0, *y0 - PY0, PY1 - *y0 };
    for (int i = 0; i < 4; i++) { if (p[i] == 0) { if (q[i] < 0) return false; } else { double t = q[i] / p[i]; if (p[i] < 0) { if (t > t1) return false; if (t > t0) t0 = t; } else { if (t < t0) return false; if (t < t1) t1 = t; } } }
    int nx0 = *x0 + (int)lrint(t0 * dx), ny0 = *y0 + (int)lrint(t0 * dy), nx1 = *x0 + (int)lrint(t1 * dx), ny1 = *y0 + (int)lrint(t1 * dy);
    *x0 = nx0; *y0 = ny0; *x1 = nx1; *y1 = ny1; return true;
}
static void line_c(int x0, int y0, int x1, int y1, uint16_t c) { if (clip_line(&x0, &y0, &x1, &y1)) gfx_line(x0, y0, x1, y1, c); }
static void dot(int x, int y, uint16_t c, int r) { if (x - r < PX0 || x + r > PX1 || y - r < PY0 || y + r > PY1) return; gfx_fill(x - r, y - r, x + r, y + r, c); }

static double nice_step(double range) { double raw = range / 6, mag = pow(10, floor(log10(raw))), n = raw / mag; double s = n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10; return s * mag; }
static void fmt_tick(double v, char *b, int n) { if (fabs(v) < 1e-12) v = 0; if (fabs(v) >= 1e5 || (fabs(v) < 1e-3 && v != 0)) snprintf(b, n, "%.1e", v); else { snprintf(b, n, "%.4g", v); } }

// ---------------- drawing ----------------
static void draw_grid(void) {
    gfx_fill(PX0, PY0, PX1, PY1, C_BG);
    double sx = nice_step(G.xmax - G.xmin), sy = nice_step(G.ymax - G.ymin);
    for (double x = ceil(G.xmin / sx) * sx; x <= G.xmax; x += sx) { int p = px(x); if (p > PX0 && p < PX1) gfx_line(p, PY0, p, PY1, C_GRID); }
    for (double y = ceil(G.ymin / sy) * sy; y <= G.ymax; y += sy) { int p = py(y); if (p > PY0 && p < PY1) gfx_line(PX0, p, PX1, p, C_GRID); }
    int ax = px(0), ay = py(0); bool axv = ax >= PX0 && ax <= PX1, ayv = ay >= PY0 && ay <= PY1;
    if (axv) gfx_line(ax, PY0, ax, PY1, C_AXIS);
    if (ayv) gfx_line(PX0, ay, PX1, ay, C_AXIS);
    int ly = ayv ? (ay + 4 < PY1 - 16 ? ay + 3 : ay - 18) : PY1 - 17; int lx = axv ? (ax + 4 < PX1 - 40 ? ax + 4 : ax - 40) : PX0 + 4;
    char b[16];
    for (double x = ceil(G.xmin / sx) * sx; x <= G.xmax; x += sx) { if (fabs(x) < sx / 2) continue; fmt_tick(x, b, sizeof b); int p = px(x) + 2; if (p + 8 * (int)strlen(b) < PX1) gfx_text(p, ly, b, C_DIM, -1, 16, 1, 1); }
    for (double y = ceil(G.ymin / sy) * sy; y <= G.ymax; y += sy) { if (fabs(y) < sy / 2) continue; fmt_tick(y, b, sizeof b); int p = py(y) - 8; if (p > PY0 && p + 16 < PY1) gfx_text(lx, p, b, C_DIM, -1, 16, 1, 1); }
}
static void draw_func(const curve_t *c, uint16_t col) {
    bool prev_ok = false; int ppx = 0, ppy = 0; double py_prev = 0;
    for (int col_i = PX0; col_i <= PX1; col_i++) {
        double y; bool ok = feval(c, xat(col_i), &y);
        if (ok) {
            double yp = PY1 - (y - G.ymin) / (G.ymax - G.ymin) * (PH - 1);
            if (yp < -3000) yp = -3000; if (yp > 3000) yp = 3000;
            int cy = (int)lrint(yp);
            if (prev_ok && fabs(yp - py_prev) < 4 * PH) line_c(ppx, ppy, col_i, cy, col);
            else if (cy >= PY0 && cy <= PY1) gfx_fill(col_i, cy, col_i, cy, col);
            ppx = col_i; ppy = cy; py_prev = yp;
        }
        prev_ok = ok;
    }
}
static void draw_implicit(const curve_t *c, uint16_t col) {
    const int cs = 5; int nx = PW / cs + 1, ny = PH / cs + 1;
    static float Fv[70][45]; if (nx > 70) nx = 70; if (ny > 45) ny = 45;
    for (int i = 0; i < nx; i++) for (int j = 0; j < ny; j++) { double F; int sx = PX0 + i * cs, sy = PY1 - j * cs; double x = xat(sx), v = G.ymin + (double)(PY1 - sy) / (PH - 1) * (G.ymax - G.ymin); Fv[i][j] = Feval(c, x, v, &F) ? (float)F : NAN; }
    for (int i = 0; i + 1 < nx; i++) for (int j = 0; j + 1 < ny; j++) {
        float a = Fv[i][j], b = Fv[i + 1][j], d = Fv[i][j + 1], e = Fv[i + 1][j + 1];
        if (isnan(a) || isnan(b) || isnan(d) || isnan(e)) continue;
        int x0 = PX0 + i * cs, y0 = PY1 - j * cs, x1 = x0 + cs, y1 = y0 - cs;   // a=(x0,y0) b=(x1,y0) d=(x0,y1) e=(x1,y1)
        int pts[4][2], n = 0;
        #define EDGE(fa, fb, xa, ya, xb, yb) if ((fa < 0) != (fb < 0)) { double t = fa / (fa - fb); pts[n][0] = (int)lrint(xa + t * ((xb) - (xa))); pts[n][1] = (int)lrint(ya + t * ((yb) - (ya))); n++; }
        EDGE(a, b, x0, y0, x1, y0) EDGE(b, e, x1, y0, x1, y1) EDGE(e, d, x1, y1, x0, y1) EDGE(d, a, x0, y1, x0, y0)
        #undef EDGE
        if (n >= 2) line_c(pts[0][0], pts[0][1], pts[1][0], pts[1][1], col);
        if (n == 4) line_c(pts[2][0], pts[2][1], pts[3][0], pts[3][1], col);
    }
}
static void draw_marks(void) {
    for (int i = 0; i < G.nmarks; i++) { int x = px(G.marks[i].x), y = py(G.marks[i].y); dot(x, y, C_TXT, 3); dot(x, y, C_CORAL, 1); }
}
static const char *feat_name(int t) { switch (t) { case F_ZERO: return "zero"; case F_MAX: return "max"; case F_MIN: return "min"; case F_YINT: return "y-int"; case F_ISECT: return "isect"; default: return "sol"; } }
static void draw_feats(void) {
    for (int i = 0; i < G.nfeat; i++) { int x = px(G.feats[i].x), y = py(G.feats[i].y); uint16_t c = i == G.fsel ? C_CORAL : C_TXT; dot(x, y, c, i == G.fsel ? 3 : 2); }
}
static void draw_integral(void) {
    if (!G.have_int || G.tcurve >= G.n || G.cv[G.tcurve].kind != CURVE_FUNC) return;
    double a = fmin(G.ia, G.ib), b = fmax(G.ia, G.ib); int p0 = px(a), p1 = px(b), zero = py(0);
    for (int p = p0; p <= p1; p += 2) { double y; if (feval(&G.cv[G.tcurve], xat(p), &y)) { int yp = py(y); int y0 = zero, y1 = yp; if (y0 > y1) { int t = y0; y0 = y1; y1 = t; } if (y0 < PY0) y0 = PY0; if (y1 > PY1) y1 = PY1; if (y0 <= y1 && p >= PX0 && p <= PX1) gfx_line(p, y0, p, y1, C_BG2 + 0x0841); } }
}
static void draw_status(void) {
    gfx_fill(0, 0, LCD_W - 1, 20, C_BG2);
    char l[64];
    if (G.sub == SUB_TRACE || G.sub == SUB_INT_A || G.sub == SUB_INT_B) {
        if (G.n == 0) { gfx_text(6, 2, "no curve", C_DIM, -1, 16, 1, 1); return; }
        curve_t *c = &G.cv[G.tcurve]; double y; char xs[16], ys[16], ds[16];
        calc_format(G.tx, xs, sizeof xs);
        if (c->kind == CURVE_FUNC && feval(c, G.tx, &y)) { calc_format(y, ys, sizeof ys); double d = deriv(c, G.tx); if (isfinite(d)) calc_format(d, ds, sizeof ds); else strcpy(ds, "-"); }
        else { strcpy(ys, "-"); strcpy(ds, "-"); }
        const char *pre = G.sub == SUB_INT_A ? "a? " : G.sub == SUB_INT_B ? "b? " : "";
        snprintf(l, sizeof l, "%s%d: x=%.9s y=%.10s dy/dx=%.8s", pre, G.tcurve + 1, xs, ys, ds);
        gfx_text(4, 2, l, ccol(G.tcurve), -1, 16, 1, 1); return;
    }
    if (G.sub == SUB_FEAT) {
        if (G.nfeat == 0) { gfx_text(6, 2, "no key features in window", C_DIM, -1, 16, 1, 1); return; }
        feat_t *f = &G.feats[G.fsel]; char xs[16], ys[16]; calc_format(f->x, xs, sizeof xs); calc_format(f->y, ys, sizeof ys);
        snprintf(l, sizeof l, "%d/%d %s  x=%.9s y=%.9s", G.fsel + 1, G.nfeat, feat_name(f->type), xs, ys);
        gfx_text(4, 2, l, C_CORAL, -1, 16, 1, 1); return;
    }
    if (G.have_int) { char a[14], b[14], v[16]; calc_format(fmin(G.ia, G.ib), a, sizeof a); calc_format(fmax(G.ia, G.ib), b, sizeof b); calc_format(G.int_val, v, sizeof v); snprintf(l, sizeof l, "integral %s..%s = %s", a, b, v); gfx_text(4, 2, l, C_CORAL, -1, 16, 1, 1); return; }
    // default: curve list
    int x = 4;
    for (int i = 0; i < G.n && x < LCD_W - 40; i++) { char t[44]; snprintf(t, sizeof t, "%d:%.16s", i + 1, G.cv[i].expr); int w = pretty_measure(t, 16, NULL); pretty_draw(t, x, 18, 16, ccol(i), NULL, 0, LCD_W); x += w + 12; }
    if (G.n == 0) { gfx_text(6, 2, "GRAPH: no curves (tools: add)", C_DIM, -1, 16, 1, 1); x = 6 + 8 * 30; }
    if (x <= LCD_W - 8 * 7 - 6) gfx_text(LCD_W - 6 - 8 * 7, 2, "<- exit", C_DIM, -1, 16, 1, 1);
}
static void draw_soft(void) {
    const char *lab[4]; graph_soft_labels(lab);
    gfx_fill(0, PY1 + 2, LCD_W - 1, LCD_H - 1, C_BG);
    for (int i = 0; i < 4; i++) {
        int x0 = 3 + i * 53, x1 = x0 + 47;
        if (!lab[i][0]) { gfx_rrect(x0, 216, x1, 238, 6, C_BG2, true); continue; }
        gfx_rrect(x0, 216, x1, 238, 6, i == 3 ? C_CORAL : C_KEY, true);
        char t[8]; snprintf(t, sizeof t, "%.5s", lab[i]); gfx_text(x0 + (47 - 8 * strlen(t)) / 2, 220, t, C_INK, -1, 16, 1, 1);
    }
    int hx = 3 + 4 * 53 + 16; uint16_t ic = G.sub == SUB_TOOLS ? C_CORAL : C_DIM;
    gfx_fill(hx + 6, 219 + 4, hx + 8, 219 + 17, ic); gfx_fill(hx + 1, 219 + 1, hx + 13, 219 + 6, ic);
    int dx = 3 + 5 * 53 + 23; for (int k = 0; k < 3; k++) gfx_fill(dx, 219 + k * 7, dx + 2, 221 + k * 7, C_DIM);
}
static void draw_tools(void) {
    gfx_fill(PX0, PY0, PX1, PY1, C_BG);
    static const char *it[] = { "1  Window (xmin xmax ymin ymax)", "2  Standard window", "3  Fit y to curves", "4  Add curve", "5  Integral a..b (trace)", "6  Clear curves", "7  Exit graph" };
    gfx_text(8, PY0 + 6, "GRAPH TOOLS", C_CORAL, -1, 16, 1, 1);
    for (int i = 0; i < 7; i++) gfx_text(16, PY0 + 30 + i * 18, it[i], C_TXT, -1, 16, 1, 1);
    char l[48]; char a[12], b[12], c[12], d[12]; fmt_tick(G.xmin, a, 12); fmt_tick(G.xmax, b, 12); fmt_tick(G.ymin, c, 12); fmt_tick(G.ymax, d, 12);
    snprintf(l, sizeof l, "window x %s..%s  y %s..%s", a, b, c, d); gfx_text(8, PY1 - 18, l, C_DIM, -1, 16, 1, 1);
}
static void draw_trace_cursor(void) {
    if (G.sub != SUB_TRACE && G.sub != SUB_INT_A && G.sub != SUB_INT_B) return;
    if (G.n == 0) return; curve_t *c = &G.cv[G.tcurve]; double y; int x = px(G.tx);
    if (c->kind == CURVE_FUNC && feval(c, G.tx, &y)) { int yp = py(y); if (yp >= PY0 && yp <= PY1) { dot(x, yp, ccol(G.tcurve), 3); dot(x, yp, C_INK, 1); } }
    line_c(x, PY0, x, PY1, C_AXIS);
    if (G.sub == SUB_INT_B) { int xa = px(G.ia); line_c(xa, PY0, xa, PY1, C_CORAL); }
}
void graph_draw(void) {
    if (G.sub == SUB_TOOLS) { draw_status(); draw_tools(); draw_soft(); return; }
    draw_grid();
    draw_integral();
    for (int i = 0; i < G.n; i++) { if (!G.cv[i].visible) continue; if (G.cv[i].kind == CURVE_FUNC) draw_func(&G.cv[i], ccol(i)); else draw_implicit(&G.cv[i], ccol(i)); }
    draw_marks();
    if (G.sub == SUB_FEAT) draw_feats();
    draw_trace_cursor();
    draw_status(); draw_soft();
}

// ---------------- features ----------------
static void add_feat(int type, int curve, double x, double y) {
    if (G.nfeat >= NFEAT) return;
    double ex = 1e-4 * (G.xmax - G.xmin), ey = 1e-4 * (G.ymax - G.ymin);
    for (int i = 0; i < G.nfeat; i++) if ((G.feats[i].type == type || type == F_SOL || G.feats[i].type == F_SOL) && fabs(G.feats[i].x - x) < ex && fabs(G.feats[i].y - y) < ey) return;
    G.feats[G.nfeat++] = (feat_t){ type, curve, x, y };
}
static double bisect(const curve_t *c, const curve_t *c2, double a, double b) {   // root of f(x) (or f-f2)
    double fa, fb, t; feval(c, a, &fa); if (c2) { feval(c2, a, &t); fa -= t; }
    for (int i = 0; i < 60; i++) { double m = 0.5 * (a + b), fm; feval(c, m, &fm); if (c2) { feval(c2, m, &t); fm -= t; } if ((fm < 0) == (fa < 0)) { a = m; fa = fm; } else b = m; }
    (void)fb; return 0.5 * (a + b);
}
static void compute_feats(void) {
    G.nfeat = 0; G.fsel = 0; const int N = 320;
    for (int ci = 0; ci < G.n; ci++) {
        curve_t *c = &G.cv[ci]; if (c->kind != CURVE_FUNC) continue;
        double y0v; if (G.xmin <= 0 && 0 <= G.xmax && feval(c, 0, &y0v)) add_feat(F_YINT, ci, 0, y0v);
        double xp = G.xmin, fp; bool okp = feval(c, xp, &fp); double sp = NAN;
        for (int i = 1; i <= N; i++) {
            double x = G.xmin + (G.xmax - G.xmin) * i / N, f; bool ok = feval(c, x, &f);
            if (ok && okp) {
                if ((f < 0) != (fp < 0) && fabs(f - fp) < 1e6) { double r = bisect(c, NULL, xp, x), yr; if (feval(c, r, &yr) && fabs(yr) < 1e-3) add_feat(F_ZERO, ci, r, 0); }
                double s = f - fp;
                if (!isnan(sp) && (s < 0) != (sp < 0) && fabs(s) < 1e6 && fabs(sp) < 1e6) {   // extremum between x-2h and x
                    double a = xp - (G.xmax - G.xmin) / N, b = x;
                    for (int k = 0; k < 50; k++) { double m1 = a + (b - a) / 3, m2 = b - (b - a) / 3, f1, f2; feval(c, m1, &f1); feval(c, m2, &f2); if (sp > 0 ? f1 < f2 : f1 > f2) a = m1; else b = m2; }
                    double xe = 0.5 * (a + b), ye; if (feval(c, xe, &ye)) add_feat(sp > 0 ? F_MAX : F_MIN, ci, xe, ye);
                }
                sp = s;
            } else sp = NAN;
            xp = x; fp = f; okp = ok;
        }
        for (int cj = ci + 1; cj < G.n; cj++) {   // intersections with later function curves
            curve_t *c2 = &G.cv[cj]; if (c2->kind != CURVE_FUNC) continue;
            double xq = G.xmin, gq; double a1, b1; bool okq = feval(c, xq, &a1) && feval(c2, xq, &b1); gq = a1 - b1;
            for (int i = 1; i <= N; i++) {
                double x = G.xmin + (G.xmax - G.xmin) * i / N, a2, b2; bool ok = feval(c, x, &a2) && feval(c2, x, &b2); double g = a2 - b2;
                if (ok && okq && (g < 0) != (gq < 0) && fabs(g - gq) < 1e6) { double r = bisect(c, c2, xq, x), yr; feval(c, r, &yr); add_feat(F_ISECT, ci, r, yr); }
                xq = x; gq = g; okq = ok;
            }
        }
    }
    for (int i = 0; i < G.nmarks; i++) add_feat(F_SOL, 0, G.marks[i].x, G.marks[i].y);
}

// ---------------- public ----------------
void graph_init(calc_state_t *cs) { memset(&G, 0, sizeof G); G.cs = cs; G.xmin = -10; G.xmax = 10; G.ymin = -6; G.ymax = 6; G.slider_last = -1; }
void graph_clear(void) { G.n = 0; G.nmarks = 0; G.nfeat = 0; G.have_int = false; G.sub = SUB_NONE; G.xmin = -10; G.xmax = 10; G.ymin = -6; G.ymax = 6; }
bool graph_add(const char *expr, int kind, int vvar) { if (G.n >= NCURVES) return false; curve_t *c = &G.cv[G.n++]; snprintf(c->expr, EXPR_MAX, "%s", expr); c->kind = kind; c->vvar = vvar; c->visible = true; return true; }
void graph_mark(double x, double y) { if (G.nmarks < 8) G.marks[G.nmarks++] = (feat_t){ F_SOL, 0, x, y }; }
void graph_open(void) { G.sub = SUB_NONE; G.have_t = false; G.tx = 0.5 * (G.xmin + G.xmax); G.tcurve = 0; }
int graph_ncurves(void) { return G.n; }
void graph_dump(void) {
    printf("GRAPH n=%d sub=%d win=[%g %g]x[%g %g] trace c=%d x=%g have_t=%d nfeat=%d fsel=%d nmarks=%d int=%d %g text=%d/%d\n",
        G.n, G.sub, G.xmin, G.xmax, G.ymin, G.ymax, G.tcurve, G.tx, G.have_t, G.nfeat, G.fsel, G.nmarks, G.have_int, G.int_val, G.text_kind, G.text_step);
    for (int i = 0; i < G.n; i++) printf(" curve%d kind=%d vvar=%d '%s'\n", i, G.cv[i].kind, G.cv[i].vvar, G.cv[i].expr);
    for (int i = 0; i < G.nfeat; i++) printf(" feat%d type=%d curve=%d (%g, %g)\n", i, G.feats[i].type, G.feats[i].curve, G.feats[i].x, G.feats[i].y);
    for (int i = 0; i < G.nmarks; i++) printf(" mark%d (%g, %g)\n", i, G.marks[i].x, G.marks[i].y);
}
bool graph_tools_open(void) { return G.sub == SUB_TOOLS; }
bool graph_wants_text(const char **prompt) { if (G.sub == SUB_TEXT) { if (prompt) *prompt = G.prompt; return true; } return false; }
void graph_soft_labels(const char *lab[4]) {
    switch (G.sub) {
        case SUB_TRACE: lab[0] = "ZM IN"; lab[1] = "ZM OUT"; lab[2] = "CURVE"; lab[3] = "DONE"; break;
        case SUB_FEAT:  lab[0] = "ZM IN"; lab[1] = "ZM OUT"; lab[2] = "NEXT"; lab[3] = "DONE"; break;
        case SUB_TOOLS: lab[0] = ""; lab[1] = ""; lab[2] = ""; lab[3] = "BACK"; break;
        case SUB_TEXT: lab[0] = ""; lab[1] = ""; lab[2] = ""; lab[3] = "CANCEL"; break;
        case SUB_INT_A: case SUB_INT_B: lab[0] = ""; lab[1] = ""; lab[2] = "CURVE"; lab[3] = "CANCEL"; break;
        default: lab[0] = "ZM IN"; lab[1] = "ZM OUT"; lab[2] = "TRACE"; lab[3] = "FEAT"; break;
    }
}
static void zoom(double f) {
    double cx = (G.sub == SUB_TRACE ? G.tx : 0.5 * (G.xmin + G.xmax)), cy = 0.5 * (G.ymin + G.ymax);
    double hx = 0.5 * (G.xmax - G.xmin) * f, hy = 0.5 * (G.ymax - G.ymin) * f;
    if (hx < 1e-9 || hx > 1e12) return;
    G.xmin = cx - hx; G.xmax = cx + hx; G.ymin = cy - hy; G.ymax = cy + hy; G.nfeat = 0;
}
static void fit_y(void) {
    double lo = INFINITY, hi = -INFINITY;
    for (int i = 0; i < G.n; i++) { if (G.cv[i].kind != CURVE_FUNC) continue; for (int p = PX0; p <= PX1; p += 2) { double y; if (feval(&G.cv[i], xat(p), &y) && fabs(y) < 1e9) { lo = fmin(lo, y); hi = fmax(hi, y); } } }
    if (!(hi > lo)) return; double m = (hi - lo) * 0.1 + 1e-9; G.ymin = lo - m; G.ymax = hi + m;
}
static void start_text(int kind) { G.sub = SUB_TEXT; G.text_kind = kind; G.text_step = 0; snprintf(G.prompt, sizeof G.prompt, kind == 0 ? "y = f(x):" : "xmin ="); }
void graph_cancel_text(void) { G.sub = SUB_NONE; }
void graph_submit_text(const char *text) {
    if (G.text_kind == 0) { if (text[0]) { uint32_t u; calc_vars_used(G.cs, text, &u); u &= ~(1u << calc_var_index('x')); if (u) { int v = __builtin_ctz(u); graph_add(text, CURVE_IMPLICIT, v); } else graph_add(text, CURVE_FUNC, calc_var_index('y')); } G.sub = SUB_NONE; G.nfeat = 0; return; }
    double v; int ep; if (calc_eval(G.cs, text, &v, &ep) != CALC_OK) return;   // stay in prompt on error
    G.win_tmp[G.text_step++] = v;
    static const char *names[] = { "xmin =", "xmax =", "ymin =", "ymax =" };
    if (G.text_step < 4) { snprintf(G.prompt, sizeof G.prompt, "%s", names[G.text_step]); return; }
    if (G.win_tmp[1] > G.win_tmp[0] && G.win_tmp[3] > G.win_tmp[2]) { G.xmin = G.win_tmp[0]; G.xmax = G.win_tmp[1]; G.ymin = G.win_tmp[2]; G.ymax = G.win_tmp[3]; }
    G.sub = SUB_NONE; G.nfeat = 0;
}
static void trace_step(int dir, bool fast) { double dx = (G.xmax - G.xmin) / (PW - 1) * (fast ? 10 : 1); G.tx += dir * dx; if (G.tx < G.xmin) { G.xmin -= dx * 20; G.xmax -= dx * 20; } if (G.tx > G.xmax) { G.xmin += dx * 20; G.xmax += dx * 20; } }
bool graph_key(int gk, int digit, bool shift, bool *exit_graph) {
    *exit_graph = false;
    if (G.sub == SUB_TOOLS) {
        if (gk == GK_DIGIT) switch (digit) {
            case 1: start_text(1); return true;
            case 2: G.xmin = -10; G.xmax = 10; G.ymin = -6; G.ymax = 6; G.sub = SUB_NONE; G.nfeat = 0; return true;
            case 3: fit_y(); G.sub = SUB_NONE; return true;
            case 4: start_text(0); return true;
            case 5: if (G.n) { G.sub = SUB_INT_A; G.have_int = false; } else G.sub = SUB_NONE; return true;
            case 6: graph_clear(); return true;
            case 7: *exit_graph = true; return true;
        }
        if (gk == GK_BACK || gk == GK_TOOLS || gk == GK_SOFT3) G.sub = SUB_NONE;
        return true;
    }
    switch (gk) {
        case GK_TOOLS: G.sub = SUB_TOOLS; return true;
        case GK_MENU: return false;
        case GK_BACK:
            if (G.sub == SUB_NONE) { if (G.have_int) { G.have_int = false; return true; } *exit_graph = true; return true; }
            G.sub = SUB_NONE; return true;
        case GK_LEFT: case GK_RIGHT: {
            int d = gk == GK_LEFT ? -1 : 1;
            if (G.sub == SUB_FEAT) { if (G.nfeat) G.fsel = (G.fsel + d + G.nfeat) % G.nfeat; return true; }
            if (G.sub == SUB_TRACE || G.sub == SUB_INT_A || G.sub == SUB_INT_B) { trace_step(d, shift); return true; }
            double w = (G.xmax - G.xmin) * (shift ? 0.5 : 0.1) * d; G.xmin += w; G.xmax += w; G.nfeat = 0; return true; }
        case GK_ENTER:
            if (G.sub == SUB_INT_A) { G.ia = G.tx; G.sub = SUB_INT_B; return true; }
            if (G.sub == SUB_INT_B) { G.ib = G.tx; G.int_val = integral(&G.cv[G.tcurve], fmin(G.ia, G.ib), fmax(G.ia, G.ib)); G.have_int = true; G.sub = SUB_NONE; return true; }
            if (G.sub == SUB_FEAT && G.nfeat) { G.sub = SUB_TRACE; G.tx = G.feats[G.fsel].x; G.tcurve = G.feats[G.fsel].curve; G.have_t = true; return true; }
            return true;
        case GK_SOFT0: if (G.sub == SUB_NONE || G.sub == SUB_TRACE || G.sub == SUB_FEAT) zoom(0.5); return true;
        case GK_SOFT1: if (G.sub == SUB_NONE || G.sub == SUB_TRACE || G.sub == SUB_FEAT) zoom(2.0); return true;
        case GK_SOFT2:
            if (G.sub == SUB_NONE) { G.sub = SUB_TRACE; if (!G.have_t) { G.tx = 0.5 * (G.xmin + G.xmax); G.have_t = true; } }
            else if (G.sub == SUB_TRACE || G.sub == SUB_INT_A || G.sub == SUB_INT_B) { if (G.n) G.tcurve = (G.tcurve + 1) % G.n; }
            else if (G.sub == SUB_FEAT && G.nfeat) G.fsel = (G.fsel + 1) % G.nfeat;
            return true;
        case GK_SOFT3:
            if (G.sub == SUB_NONE) { compute_feats(); G.sub = SUB_FEAT; }
            else if (G.sub == SUB_TEXT) G.sub = SUB_NONE;
            else G.sub = SUB_NONE;
            return true;
        case GK_DIGIT: return false;
    }
    return false;
}
void graph_touch(uint16_t mask, uint16_t prev) {
    uint16_t pressed = mask & ~prev; bool changed = false;
    double hy = (G.ymax - G.ymin) * 0.1;
    if (pressed & (1 << 3)) { G.ymin += hy; G.ymax += hy; changed = true; }
    if (pressed & (1 << 4)) { G.ymin -= hy; G.ymax -= hy; changed = true; }
    static const int SL[6] = {2, 1, 0, 8, 7, 6};
    int idx = -1; for (int i = 0; i < 6; i++) if (mask & (1 << SL[i])) { idx = i; break; }
    uint32_t now = now_ms();
    if (idx >= 0 && G.slider_last < 0) { G.slider_last = idx; G.slider_moved = false; G.slider_t0 = now; G.slider_rep = now; }
    else if (idx >= 0) {
        int d = idx - G.slider_last;
        if (d) { if (G.sub == SUB_TRACE) trace_step(d, true); else { double w = (G.xmax - G.xmin) * 0.08 * d; G.xmin += w; G.xmax += w; } G.slider_last = idx; G.slider_moved = true; changed = true; }
        else if ((idx == 0 || idx == 5) && now - G.slider_t0 > 400 && now - G.slider_rep > 150) { int dd = idx == 0 ? -1 : 1; if (G.sub == SUB_TRACE) trace_step(dd, false); else { double w = (G.xmax - G.xmin) * 0.04 * dd; G.xmin += w; G.xmax += w; } G.slider_rep = now; changed = true; }
    } else if (G.slider_last >= 0) {
        if (!G.slider_moved && now - G.slider_t0 < 400 && (G.slider_last == 0 || G.slider_last == 5)) { int dd = G.slider_last == 0 ? -1 : 1; if (G.sub == SUB_TRACE) trace_step(dd, false); else { double w = (G.xmax - G.xmin) * 0.04 * dd; G.xmin += w; G.xmax += w; } changed = true; }
        G.slider_last = -1;
    }
    if (changed) { G.nfeat = 0; if (G.sub == SUB_FEAT) G.sub = SUB_NONE; graph_draw(); }
}
