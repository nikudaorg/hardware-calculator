#include "pretty.h"
#include "board.h"
#include "calc.h"
#include <string.h>
#include <ctype.h>
#include <stdlib.h>

// ---- layout tree ----
enum { N_CHAR, N_SYM, N_SEQ, N_SUP, N_SQRT, N_FRAC };
typedef struct node {
    uint8_t kind; uint8_t size; int16_t w, h, d;      // h above the baseline, d below it
    int16_t src0, src1; int c;                        // c: char / symbol; N_FRAC: source index of the '/'
    int16_t pstart, pend;                             // N_SEQ: hidden bracket positions (-1 if none)
    struct node *a, *b; struct node *next;
} node_t;
#define POOL 320
static node_t pool[POOL]; static int npool;
static const unsigned char *SRC; static int SRCLEN; static int LAST_D;

static node_t *nn(uint8_t kind, uint8_t size, int src0, int src1) { if (npool >= POOL) return NULL; node_t *n = &pool[npool++]; memset(n, 0, sizeof *n); n->kind = kind; n->size = size; n->src0 = src0; n->src1 = src1; n->pstart = n->pend = -1; return n; }
static int cw(int size) { return size == 24 ? 12 : 8; }
static int script_size(int size) { return 16; }
static int raise_px(int size) { return size == 24 ? 10 : 7; }
static int axis_px(int size) { return size == 24 ? 11 : 8; }      // height of the fraction bar above the baseline

static node_t *parse_seq(int *i, int size, int depth, bool stop_comma);
static node_t *atom_for_sup(int *i, int size, int depth);
static node_t *parse_operand(int *i, int size, int depth);

static node_t *seq_append(node_t *seq, node_t *n) { if (!n) return seq; if (!seq->a) seq->a = n; else seq->b->next = n; seq->b = n; return seq; }
static void resize(node_t *n, int size) { for (; n; n = n->next) { n->size = size; if (n->kind == N_SUP) { resize(n->a, size); resize(n->b, size); } else { resize(n->a, size); resize(n->b, size); } } }
static void measure(node_t *n) {
    if (!n) return;
    switch (n->kind) {
        case N_CHAR: case N_SYM: n->w = cw(n->size); n->h = n->size; n->d = 0; break;
        case N_SEQ: { n->w = 0; n->h = n->size; n->d = 0; for (node_t *c = n->a; c; c = c->next) { measure(c); n->w += c->w; if (c->h > n->h) n->h = c->h; if (c->d > n->d) n->d = c->d; } break; }
        case N_SUP: { measure(n->a); measure(n->b); int hb = n->a ? n->a->h : n->size; int he = n->b ? n->b->h : 0; n->w = (n->a ? n->a->w : 0) + (n->b ? n->b->w : 0) + 1; int top = raise_px(n->size) + he; n->h = hb > top ? hb : top; n->d = n->a ? n->a->d : 0; break; }
        case N_SQRT: { measure(n->a); measure(n->b); int rw = n->b ? n->b->w : cw(n->size), rh = n->b ? n->b->h : n->size; n->w = (n->a ? n->a->w : 0) + cw(n->size) + rw + 3; n->h = rh + 4; if (n->a && n->a->h + rh / 2 > n->h) n->h = n->a->h + rh / 2; n->d = n->b ? n->b->d : 0; break; }
        case N_FRAC: {
            measure(n->a); measure(n->b);
            int nw = n->a ? n->a->w : cw(16), dw = (n->b && n->b->a) ? n->b->w : cw(16);
            n->w = (nw > dw ? nw : dw) + 6; int ax = axis_px(n->size);
            n->h = ax + 2 + (n->a ? n->a->h + n->a->d : 16);
            n->d = -ax + 2 + ((n->b && n->b->a) ? n->b->h + n->b->d : 16); if (n->d < 0) n->d = 0;
            break; }
    }
}
static bool starts(int i, const char *w) { return strncmp((const char *)SRC + i, w, strlen(w)) == 0; }
static const char *FUNCS[] = { "asin(", "acos(", "atan(", "sin(", "cos(", "tan(", "log(", "ln(", "abs(", "exp(", "Ans" };
static bool is_call_at(int i) { if (starts(i, "sqrt(") || starts(i, "root(")) return true; for (unsigned k = 0; k < sizeof FUNCS / sizeof FUNCS[0]; k++) if (FUNCS[k][strlen(FUNCS[k]) - 1] == '(' && starts(i, FUNCS[k])) return true; return false; }

// ---- backward operand detection for the numerator of a fraction ----
static int atom_start_back(int e) {           // simple atom ending at e (exclusive): (group) / call(...) / number / letter / symbol
    if (e <= 0) return e;
    unsigned char c = SRC[e - 1];
    if (c == ')') {
        int par = 0, q = e - 1;
        for (; q >= 0; q--) { if (SRC[q] == ')') par++; else if (SRC[q] == '(') { par--; if (par == 0) break; } }
        if (q < 0) return e;
        int f = q; while (f > 0 && isalpha(SRC[f - 1])) f--;
        if (f < q && is_call_at(f)) q = f;
        return q;
    }
    if (isdigit(c) || c == '.') {
        int q = e; while (q > 0 && (isdigit(SRC[q - 1]) || SRC[q - 1] == '.')) q--;
        if (q > 1 && SRC[q - 1] == 'E' && (isdigit(SRC[q - 2]) || SRC[q - 2] == '.')) { q--; while (q > 0 && (isdigit(SRC[q - 1]) || SRC[q - 1] == '.')) q--; }
        return q;
    }
    if (e >= 3 && !strncmp((const char *)SRC + e - 3, "Ans", 3)) return e - 3;
    if (e >= 2 && !strncmp((const char *)SRC + e - 2, "pi", 2)) return e - 2;
    if (isalpha(c) || c == CH_PI || c == CH_TAU || c == CH_THETA) return e - 1;
    return e;
}
static int operand_start(int end) {
    int p = end;
    for (;;) {                                 // strip trailing exponents: x^2, x^-2, x^(..), x²
        if (p > 0 && SRC[p - 1] == 0xB2) { p--; continue; }
        int q = atom_start_back(p);
        if (q < p && q > 0 && SRC[q - 1] == '^') { p = q - 1; continue; }
        if (q < p && q > 1 && (SRC[q - 1] == '-' || SRC[q - 1] == '+') && SRC[q - 2] == '^') { p = q - 2; continue; }
        break;
    }
    return atom_start_back(p);
}

static node_t *parse_item(int *i, int size, int depth, node_t *seq) {
    unsigned char c = SRC[*i]; int s = *i;
    if (c == 0) return NULL;
    if (starts(*i, "sqrt(")) { *i += 5; node_t *n = nn(N_SQRT, size, s, *i); if (!n) return NULL; n->b = parse_seq(i, size, depth + 1, false); if (SRC[*i] == ')') { n->b->src1 = *i; (*i)++; } n->src1 = *i; return n; }
    if (starts(*i, "root(")) { *i += 5; node_t *n = nn(N_SQRT, size, s, *i); if (!n) return NULL; n->a = parse_seq(i, script_size(size), depth + 1, true); if (SRC[*i] == ',') (*i)++; n->b = parse_seq(i, size, depth + 1, false); if (SRC[*i] == ')') { n->b->src1 = *i; (*i)++; } n->src1 = *i; return n; }
    if (starts(*i, "pi")) { *i += 2; node_t *n = nn(N_SYM, size, s, *i); if (n) n->c = CH_PI; return n; }
    if (c == CH_PI || c == CH_TAU || c == CH_THETA) { (*i)++; node_t *n = nn(N_SYM, size, s, *i); if (n) n->c = c; return n; }
    if (c == '^' || c == 0xB2) {
        (*i)++;
        node_t *base = NULL;
        if (seq->a) {   // pop last item of seq as base
            node_t *prev = NULL; for (node_t *k = seq->a; k && k->next; k = k->next) prev = k;
            base = seq->b; if (prev) { prev->next = NULL; seq->b = prev; } else { seq->a = seq->b = NULL; }
            base->next = NULL;
        }
        node_t *n = nn(N_SUP, size, s, *i); if (!n) return NULL; n->a = base;
        if (c == 0xB2) { node_t *e = nn(N_CHAR, script_size(size), s, *i); if (e) e->c = '2'; n->b = e; }
        else n->b = atom_for_sup(i, script_size(size), depth + 1);
        n->src1 = *i; return n;
    }
    if (c == '/' || c == CH_DIV) {
        int p = operand_start(*i);
        if (p < *i && seq->a) {
            node_t *num = nn(N_SEQ, script_size(size), p, *i); if (!num) return NULL;
            node_t *prev = NULL, *first = NULL;
            for (node_t *k = seq->a; k; k = k->next) { if (k->src1 > p) { first = k; break; } prev = k; }
            if (first) { if (prev) { prev->next = NULL; seq->b = prev; } else seq->a = seq->b = NULL; }
            node_t *list = first;
            if (list && list->kind == N_CHAR && list->c == '(' && list->src0 == p) {         // hide the brackets around the numerator
                node_t *last = list; while (last->next) last = last->next;
                if (last != list && last->kind == N_CHAR && last->c == ')' && last->src1 == *i) {
                    num->pstart = p; num->pend = last->src0; list = list->next;
                    if (list == last) list = NULL; else { node_t *q = list; while (q->next != last) q = q->next; q->next = NULL; }
                }
            }
            for (node_t *k = list; k;) { node_t *nx = k->next; k->next = NULL; seq_append(num, k); k = nx; }
            resize(num->a, script_size(size));
            (*i)++;
            node_t *fr = nn(N_FRAC, size, s, *i); if (!fr) return NULL; fr->a = num; fr->c = s;
            fr->b = parse_operand(i, script_size(size), depth);
            fr->src1 = *i; return fr;
        }
    }
    for (unsigned k = 0; k < sizeof FUNCS / sizeof FUNCS[0]; k++) if (starts(*i, FUNCS[k])) {
        int l = strlen(FUNCS[k]);
        for (int q = 0; q < l; q++) { node_t *ch = nn(N_CHAR, size, *i, *i + 1); if (!ch) return NULL; ch->c = SRC[*i]; (*i)++; if (q < l - 1) seq_append(seq, ch); else return ch; }
    }
    if (isdigit(c) || c == '.') {   // number, maybe with E exponent -> x10^n
        while (isdigit(SRC[*i]) || SRC[*i] == '.') { node_t *ch = nn(N_CHAR, size, *i, *i + 1); if (!ch) return NULL; ch->c = SRC[*i]; (*i)++; if (SRC[*i] == 'E' || isdigit(SRC[*i]) || SRC[*i] == '.') seq_append(seq, ch); else return ch; }
        if (SRC[*i] == 'E') {
            int es = *i; (*i)++;
            node_t *x = nn(N_CHAR, size, es, es + 1); if (!x) return NULL; x->c = 0xD7; seq_append(seq, x);
            node_t *d1 = nn(N_CHAR, size, es, es + 1); if (!d1) return NULL; d1->c = '1'; seq_append(seq, d1);
            node_t *d0 = nn(N_CHAR, size, es, es + 1); if (!d0) return NULL; d0->c = '0';
            node_t *sup = nn(N_SUP, size, es, es + 1); if (!sup) return NULL; sup->a = d0;
            node_t *e = nn(N_SEQ, script_size(size), *i, *i); if (!e) return NULL;
            if (SRC[*i] == '-' || SRC[*i] == '+') { node_t *ch = nn(N_CHAR, script_size(size), *i, *i + 1); if (!ch) return NULL; ch->c = SRC[*i]; (*i)++; seq_append(e, ch); }
            while (isdigit(SRC[*i])) { node_t *ch = nn(N_CHAR, script_size(size), *i, *i + 1); if (!ch) return NULL; ch->c = SRC[*i]; (*i)++; seq_append(e, ch); }
            e->src1 = *i; sup->b = e; sup->src1 = *i; return sup;
        }
        return NULL;
    }
    (*i)++; node_t *n = nn(N_CHAR, size, s, *i); if (n) n->c = c; return n;
}
static node_t *parse_seq(int *i, int size, int depth, bool stop_comma) {
    node_t *seq = nn(N_SEQ, size, *i, *i); if (!seq) return NULL;
    int par = 0;
    while (SRC[*i]) {
        unsigned char c = SRC[*i];
        if (depth > 0 && c == ')' && par == 0) break;
        if (stop_comma && c == ',' && par == 0) break;
        if (c == '(') par++; else if (c == ')') par--;
        node_t *n = parse_item(i, size, depth, seq);
        if (!n) { if (npool >= POOL) break; continue; }
        seq_append(seq, n);
    }
    seq->src1 = *i; return seq;
}
static node_t *atom_for_sup(int *i, int size, int depth) {   // exponent: signed number, letter/symbol, or ( ... )
    node_t *seq = nn(N_SEQ, size, *i, *i); if (!seq) return NULL;
    if (SRC[*i] == '-' || SRC[*i] == '+') { node_t *ch = nn(N_CHAR, size, *i, *i + 1); if (!ch) return NULL; ch->c = SRC[*i]; (*i)++; seq_append(seq, ch); }
    if (SRC[*i] == '(') {
        (*i)++; node_t *inner = parse_seq(i, size, depth + 1, false); if (SRC[*i] == ')') (*i)++;
        for (node_t *k = inner ? inner->a : NULL; k;) { node_t *nx = k->next; k->next = NULL; seq_append(seq, k); k = nx; }
    } else if (isdigit(SRC[*i]) || SRC[*i] == '.') {
        while (isdigit(SRC[*i]) || SRC[*i] == '.') { node_t *ch = nn(N_CHAR, size, *i, *i + 1); if (!ch) break; ch->c = SRC[*i]; (*i)++; seq_append(seq, ch); }
    } else if (SRC[*i]) {
        node_t *n = parse_item(i, size, depth, seq); seq_append(seq, n);
    }
    seq->src1 = *i; return seq;
}
static node_t *parse_operand(int *i, int size, int depth) {   // denominator: one operand (with brackets hidden) plus trailing exponents
    node_t *seq = nn(N_SEQ, size, *i, *i); if (!seq) return NULL;
    if (SRC[*i] == '-') { node_t *ch = nn(N_CHAR, size, *i, *i + 1); if (!ch) return NULL; ch->c = '-'; (*i)++; seq_append(seq, ch); }
    unsigned char c = SRC[*i];
    if (c == '(') {
        seq->pstart = *i; (*i)++; node_t *inner = parse_seq(i, size, depth + 1, false);
        seq->pend = *i; if (SRC[*i] == ')') (*i)++;
        for (node_t *k = inner ? inner->a : NULL; k;) { node_t *nx = k->next; k->next = NULL; seq_append(seq, k); k = nx; }
    } else if (is_call_at(*i)) {
        int par = 0;
        do { node_t *n = parse_item(i, size, depth, seq); if (!n) break; seq_append(seq, n); if (n->kind == N_CHAR && n->c == '(') par++; else if (n->kind == N_CHAR && n->c == ')') par--; } while (par > 0 && SRC[*i]);
    } else if (c && c != ')' && c != ',' && c != '=' && !strchr("+*/", c) && c != 0xD7 && c != CH_DIV) {
        node_t *n = parse_item(i, size, depth, seq); seq_append(seq, n);
    }
    while (SRC[*i] == '^' || SRC[*i] == 0xB2) { node_t *n = parse_item(i, size, depth, seq); if (!n) break; seq_append(seq, n); }
    seq->src1 = *i; return seq;
}

// ---- drawing ----
static cpos_t *POS; static int CLIP0, CLIP1; static uint16_t COLOR; static bool END_SET; static cpos_t END_POS;
static void setpos(int s0, int s1, int x, int ytop, int h) { if (!POS) return; if (s1 > SRCLEN) s1 = SRCLEN; for (int k = s0; k < s1; k++) { POS[k].x = x; POS[k].ytop = ytop; POS[k].h = h; } }
static void draw_sym(int c, int x, int ytop, int size) {
    if (x < CLIP0 || x + cw(size) > CLIP1) return;
    if (size == 24) {
        switch (c) {
            case CH_PI: gfx_fill(x + 1, ytop + 6, x + 11, ytop + 7, COLOR); gfx_fill(x + 3, ytop + 8, x + 4, ytop + 19, COLOR); gfx_fill(x + 8, ytop + 8, x + 9, ytop + 19, COLOR); gfx_fill(x + 7, ytop + 17, x + 10, ytop + 19, COLOR); break;
            case CH_TAU: gfx_fill(x + 1, ytop + 7, x + 10, ytop + 8, COLOR); gfx_fill(x + 5, ytop + 9, x + 6, ytop + 19, COLOR); gfx_fill(x + 7, ytop + 18, x + 9, ytop + 19, COLOR); break;
            case CH_THETA: gfx_fg(COLOR); lt_wait_busy(); for (int rr = 0; rr < 2; rr++) gfx_ellipse(x + 6, ytop + 12, 4 - rr, 8 - rr, COLOR); gfx_fill(x + 3, ytop + 11, x + 9, ytop + 12, COLOR); break;
        }
    } else {
        switch (c) {
            case CH_PI: gfx_fill(x + 0, ytop + 4, x + 7, ytop + 4, COLOR); gfx_fill(x + 2, ytop + 5, x + 2, ytop + 12, COLOR); gfx_fill(x + 5, ytop + 5, x + 5, ytop + 12, COLOR); gfx_fill(x + 5, ytop + 12, x + 6, ytop + 12, COLOR); break;
            case CH_TAU: gfx_fill(x + 1, ytop + 4, x + 6, ytop + 4, COLOR); gfx_fill(x + 3, ytop + 5, x + 3, ytop + 12, COLOR); gfx_fill(x + 4, ytop + 12, x + 5, ytop + 12, COLOR); break;
            case CH_THETA: gfx_ellipse(x + 4, ytop + 8, 3, 5, COLOR); gfx_fill(x + 2, ytop + 8, x + 6, ytop + 8, COLOR); break;
        }
    }
}
static void draw(node_t *n, int x, int ybottom) {
    if (!n) return;
    switch (n->kind) {
        case N_CHAR: {
            int ytop = ybottom - n->size; setpos(n->src0, n->src1, x, ytop, n->size);
            if (x >= CLIP0 && x + n->w <= CLIP1) { char t[2] = { (char)n->c, 0 }; gfx_text(x, ytop, t, COLOR, -1, n->size == 24 ? 24 : 16, 1, 1); }
            break; }
        case N_SYM: { int ytop = ybottom - n->size; setpos(n->src0, n->src1, x, ytop, n->size); draw_sym(n->c, x, ytop, n->size); break; }
        case N_SEQ: {
            setpos(n->src0, n->src0, x, ybottom - n->size, n->size); int cx = x;
            for (node_t *c = n->a; c; c = c->next) { draw(c, cx, ybottom); cx += c->w; }
            if (n->pstart >= 0) { setpos(n->pstart, n->pstart + 1, x, ybottom - n->h, n->h + n->d); setpos(n->pend, n->pend + 1, x + n->w, ybottom - n->h, n->h + n->d); }
            break; }
        case N_SUP: {
            int bx = x; if (n->a) { draw(n->a, bx, ybottom); bx += n->a->w; }
            int eb = ybottom - raise_px(n->size);
            setpos(n->src0, n->src0 + 1, bx, eb - (n->b ? n->b->h : 16), n->b ? n->b->h : 16);   // the '^' itself maps to exponent start
            if (n->b) draw(n->b, bx + 1, eb);
            break; }
        case N_SQRT: {
            int top = ybottom - n->h; int ix = x; int bot = ybottom + n->d;
            if (n->a) { draw(n->a, ix, ybottom - (n->b ? n->b->h : n->size) / 2 - 2); ix += n->a->w; }
            int sw = cw(n->size); int rx = ix + sw + 2, rw = n->b ? n->b->w : cw(n->size);
            setpos(n->src0, n->src0 + 5, ix, top, n->h + n->d);
            if (ix >= CLIP0 && rx + rw <= CLIP1) {
                int mid = bot - (bot - top) * 45 / 100;
                gfx_line(ix + 1, mid, ix + 4, bot - 2, COLOR); gfx_line(ix + 2, mid, ix + 5, bot - 2, COLOR);
                gfx_line(ix + 4, bot - 2, ix + sw - 1, top + 1, COLOR); gfx_line(ix + 5, bot - 2, ix + sw, top + 1, COLOR);
                gfx_fill(ix + sw - 1, top, rx + rw, top + 1, COLOR);
            }
            if (n->b) { draw(n->b, rx, ybottom); if (n->b->src1 < n->src1) setpos(n->b->src1, n->b->src1 + 1, rx + rw, top, n->h + n->d); }   // ')' -> end of radicand
            break; }
        case N_FRAC: {
            int bar = ybottom - axis_px(n->size);
            node_t *num = n->a, *den = n->b; bool den_empty = !(den && den->a);
            int nw = num ? num->w : cw(16), dw = den_empty ? cw(16) : den->w;
            int numx = x + (n->w - nw) / 2, denx = x + (n->w - dw) / 2;
            int num_yb = bar - 2 - (num ? num->d : 0), num_top = num_yb - (num ? num->h : 16);
            if (num) draw(num, numx, num_yb);
            if (x >= CLIP0 && x + n->w <= CLIP1) gfx_fill(x + 1, bar, x + n->w - 2, bar, COLOR);
            int den_top = bar + 2;
            if (!den_empty) draw(den, denx, den_top + den->h);
            else if (denx >= CLIP0 && denx + dw <= CLIP1) gfx_box(denx, den_top + 2, denx + dw - 1, den_top + 14, COLOR);
            setpos(n->c, n->c + 1, numx + nw, num_top, num_yb - num_top);                           // cursor before '/' = end of numerator
            if (den_empty) { END_SET = (n->src1 >= SRCLEN); END_POS.x = denx; END_POS.ytop = den_top; END_POS.h = 16; }
            break; }
    }
}
static node_t *build(const char *src, int size) {
    SRC = (const unsigned char *)src; SRCLEN = strlen(src); npool = 0; int i = 0;
    node_t *root = parse_seq(&i, size, 0, false); measure(root); LAST_D = root ? root->d : 0; return root;
}
int pretty_measure(const char *src, int size, int *height) { node_t *r = build(src, size); if (!r) { if (height) *height = size; return 0; } if (height) *height = r->h; return r->w; }
int pretty_last_descent(void) { return LAST_D; }
void pretty_draw(const char *src, int x, int ybottom, int size, uint16_t color, cpos_t *pos, int clip_x0, int clip_x1) {
    node_t *r = build(src, size); if (!r) return;
    POS = pos; CLIP0 = clip_x0; CLIP1 = clip_x1; COLOR = color; END_SET = false;
    if (pos) for (int k = 0; k <= SRCLEN; k++) { pos[k].x = x + r->w; pos[k].ytop = ybottom - size; pos[k].h = size; }
    draw(r, x, ybottom);
    if (pos) { if (END_SET) pos[SRCLEN] = END_POS; else { pos[SRCLEN].x = x + r->w; pos[SRCLEN].ytop = ybottom - size; pos[SRCLEN].h = size; } }
}
