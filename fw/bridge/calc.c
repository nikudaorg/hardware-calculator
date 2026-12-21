#include "calc.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>

#define CH_SQR 0xB2

typedef struct { const unsigned char *s; int i; calc_state_t *st; calc_err_t err; int errpos; int depth; uint32_t used, undef; bool collect; } P;

static void fail(P *p, calc_err_t e) { if (!p->err) { p->err = e; p->errpos = p->i; } }
static void ws(P *p) { while (p->s[p->i] == ' ') p->i++; }
static bool peek(P *p, int c) { ws(p); return p->s[p->i] == c; }
static bool accept(P *p, int c) { if (peek(p, c)) { p->i++; return true; } return false; }
static bool starts(P *p, const char *w) { ws(p); return strncmp((const char *)p->s + p->i, w, strlen(w)) == 0; }
static double expr(P *p);
static double to_rad(P *p, double x) { return p->st->deg ? x * M_PI / 180.0 : x; }
static double from_rad(P *p, double x) { return p->st->deg ? x * 180.0 / M_PI : x; }

static const struct { const char *n; int f; } FUNCS[] = {
    {"asin(", 4}, {"acos(", 5}, {"atan(", 6}, {"sin(", 1}, {"cos(", 2}, {"tan(", 3},
    {"log(", 7}, {"ln(", 8}, {"sqrt(", 9}, {"abs(", 10}, {"exp(", 11}, {"root(", 12},
};

static double variable(P *p, int c) {
    int idx = calc_var_index(c);
    p->i++;
    if (idx == 'e' - 'a') return M_E;
    if (idx == 'i' - 'a') { fail(p, CALC_COMPLEX); return 0; }
    p->used |= 1u << idx;
    if (!p->st->defined[idx]) { p->undef |= 1u << idx; if (!p->collect) { p->i--; fail(p, CALC_UNDEF); p->i++; } return 0; }
    return p->st->vars[idx];
}
static double primary(P *p) {
    ws(p);
    unsigned char c = p->s[p->i];
    if (isdigit(c) || c == '.') {
        char *end; double v = strtod((const char *)p->s + p->i, &end);
        int n = (int)(end - (const char *)(p->s + p->i));
        if (n == 0) { fail(p, CALC_SYNTAX); return 0; }
        p->i += n; return v;
    }
    if (accept(p, '(')) { double v = expr(p); if (!accept(p, ')')) fail(p, CALC_PAREN); return v; }
    for (unsigned k = 0; k < sizeof FUNCS / sizeof FUNCS[0]; k++) if (starts(p, FUNCS[k].n)) {
        p->i += strlen(FUNCS[k].n); double a = expr(p), b = 0;
        if (FUNCS[k].f == 12) { if (!accept(p, ',')) fail(p, CALC_SYNTAX); b = expr(p); }
        if (!accept(p, ')')) fail(p, CALC_PAREN);
        switch (FUNCS[k].f) {
            case 1: return sin(to_rad(p, a));  case 2: return cos(to_rad(p, a));  case 3: return tan(to_rad(p, a));
            case 4: return from_rad(p, asin(a)); case 5: return from_rad(p, acos(a)); case 6: return from_rad(p, atan(a));
            case 7: return log10(a); case 8: return log(a); case 9: return sqrt(a); case 10: return fabs(a); case 11: return exp(a);
            case 12: return (a == 3 && b < 0) ? -cbrt(-b) : pow(b, 1.0 / a);   // root(n, x)
        }
    }
    if (starts(p, "pi"))  { p->i += 2; return M_PI; }
    if (c == CH_PI) { p->i++; return M_PI; }
    if (starts(p, "Ans")) { p->i += 3; return p->st->ans; }
    if (isalpha(c) || c == CH_TAU || c == CH_THETA) return variable(p, c);
    fail(p, CALC_SYNTAX); return 0;
}
static double postfix(P *p) {
    double v = primary(p);
    for (;;) {
        if (accept(p, CH_SQR)) v = v * v;
        else if (accept(p, '!')) { if (v < 0 || v > 170 || v != floor(v)) { fail(p, CALC_MATH); return 0; } double r = 1; for (int k = 2; k <= (int)v; k++) r *= k; v = r; }
        else if (accept(p, '%')) v /= 100.0;
        else break;
    }
    return v;
}
static double unary(P *p);
static double power(P *p) { double b = postfix(p); if (accept(p, '^')) { double e = unary(p); return pow(b, e); } return b; }
static double unary(P *p) { if (accept(p, '-')) return -unary(p); if (accept(p, '+')) return unary(p); return power(p); }
static bool implicit_start(P *p) { ws(p); unsigned char c = p->s[p->i]; return c == '(' || isalpha(c) || c == CH_TAU || c == CH_THETA || c == CH_PI; }
static double term(P *p) {
    double v = unary(p);
    for (;;) {
        if (accept(p, CH_MUL) || accept(p, '*')) v *= unary(p);
        else if (accept(p, CH_DIV) || accept(p, '/')) { double d = unary(p); v /= d; }
        else if (implicit_start(p)) v *= unary(p);
        else break;
        if (p->err) break;
    }
    return v;
}
static double expr(P *p) {
    if (++p->depth > 64) { fail(p, CALC_SYNTAX); return 0; }
    double v = term(p);
    for (;;) {
        if (accept(p, '+')) v += term(p);
        else if (accept(p, '-')) v -= term(p);
        else break;
        if (p->err) break;
    }
    p->depth--;
    return v;
}

void calc_init(calc_state_t *s) { memset(s, 0, sizeof *s); s->deg = true; }

static calc_err_t eval_p(P *p, const char *e, double *out) {
    p->s = (const unsigned char *)e; p->i = 0; p->err = CALC_OK; p->errpos = 0; p->depth = 0;
    ws(p);
    if (!p->s[p->i]) return CALC_SYNTAX;
    double v = expr(p);
    ws(p);
    if (!p->err && p->s[p->i]) fail(p, p->s[p->i] == ')' ? CALC_PAREN : CALC_SYNTAX);
    if (!p->err && (isnan(v) || isinf(v))) fail(p, CALC_MATH);
    if (p->err) return p->err;
    *out = v; return CALC_OK;
}
calc_err_t calc_eval(calc_state_t *s, const char *e, double *out, int *errpos) {
    P p = {0}; p.st = s;
    calc_err_t r = eval_p(&p, e, out);
    if (errpos) *errpos = p.errpos;
    return r;
}
uint32_t calc_vars_used(const calc_state_t *s, const char *e, uint32_t *undef) {
    P p = {0}; p.st = (calc_state_t *)s; p.collect = true; double v;
    const char *m = strchr(e, '=');
    if (m) {   // equation: scan both sides
        char lhs[128]; int ll = (int)(m - e); if (ll >= (int)sizeof lhs) ll = sizeof lhs - 1; memcpy(lhs, e, ll); lhs[ll] = 0;
        eval_p(&p, lhs, &v); uint32_t used = p.used, undef1 = p.undef;
        memset(&p, 0, sizeof p); p.st = (calc_state_t *)s; p.collect = true; eval_p(&p, m + 1, &v);
        p.used |= used; p.undef |= undef1;
    } else eval_p(&p, e, &v);
    if (undef) *undef = p.undef;
    return p.used;
}

// ---------------- numeric solver ----------------
typedef struct { calc_state_t *s; const char *const *eqs; int neq; int idx[3]; int n; } sys_t;

static bool residuals(sys_t *S, const double *x, double *f) {
    for (int k = 0; k < S->n; k++) { S->s->vars[S->idx[k]] = x[k]; S->s->defined[S->idx[k]] = true; }
    for (int q = 0; q < S->neq; q++) {
        const char *eq = S->eqs[q]; const char *m = strchr(eq, '=');
        char lhs[128]; int ll = (int)(m - eq); if (ll >= (int)sizeof lhs) ll = sizeof lhs - 1;
        memcpy(lhs, eq, ll); lhs[ll] = 0;
        double a, b; int ep;
        if (calc_eval(S->s, lhs, &a, &ep) != CALC_OK) return false;
        if (calc_eval(S->s, m + 1, &b, &ep) != CALC_OK) return false;
        f[q] = a - b;
    }
    return true;
}
static bool solve_lin(int n, double A[3][3], double *b) {   // Gaussian elimination with partial pivot
    for (int c = 0; c < n; c++) {
        int piv = c; for (int r = c + 1; r < n; r++) if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
        if (fabs(A[piv][c]) < 1e-14) return false;
        if (piv != c) { for (int k = 0; k < n; k++) { double t = A[c][k]; A[c][k] = A[piv][k]; A[piv][k] = t; } double t = b[c]; b[c] = b[piv]; b[piv] = t; }
        for (int r = c + 1; r < n; r++) { double m = A[r][c] / A[c][c]; for (int k = c; k < n; k++) A[r][k] -= m * A[c][k]; b[r] -= m * b[c]; }
    }
    for (int r = n - 1; r >= 0; r--) { double s = b[r]; for (int k = r + 1; k < n; k++) s -= A[r][k] * b[k]; b[r] = s / A[r][r]; }
    return true;
}
static bool jac_singular(sys_t *S, double *x) {
    int n = S->n; double f[3], f2[3], A[3][3], b[3] = {0};
    if (!residuals(S, x, f)) return true;
    for (int k = 0; k < n; k++) { double h = 1e-6 * fmax(1.0, fabs(x[k])); double xs = x[k]; x[k] += h; if (!residuals(S, x, f2)) return true; x[k] = xs; for (int q = 0; q < n; q++) A[q][k] = (f2[q] - f[q]) / h; }
    double scale = 0; for (int q = 0; q < n; q++) for (int k = 0; k < n; k++) scale = fmax(scale, fabs(A[q][k]));
    if (scale == 0) return true;
    // elimination with relative pivot threshold
    for (int c = 0; c < n; c++) {
        int piv = c; for (int r = c + 1; r < n; r++) if (fabs(A[r][c]) > fabs(A[piv][c])) piv = r;
        if (fabs(A[piv][c]) < 1e-6 * scale) return true;
        if (piv != c) for (int k = 0; k < n; k++) { double t = A[c][k]; A[c][k] = A[piv][k]; A[piv][k] = t; }
        for (int r = c + 1; r < n; r++) { double m = A[r][c] / A[c][c]; for (int k = c; k < n; k++) A[r][k] -= m * A[c][k]; }
    }
    (void)b; return false;
}
static bool newton(sys_t *S, double *x) {
    int n = S->n; double f[3], f2[3], step[3]; double A[3][3];
    for (int it = 0; it < 60; it++) {
        if (!residuals(S, x, f)) return false;
        double norm = 0; for (int q = 0; q < n; q++) norm = fmax(norm, fabs(f[q]));
        if (norm < 1e-11) return true;
        for (int k = 0; k < n; k++) {
            double h = 1e-6 * fmax(1.0, fabs(x[k])); double xs = x[k]; x[k] += h;
            if (!residuals(S, x, f2)) return false;
            x[k] = xs;
            for (int q = 0; q < n; q++) A[q][k] = (f2[q] - f[q]) / h;
        }
        for (int q = 0; q < n; q++) step[q] = -f[q];
        if (!solve_lin(n, A, step)) return false;
        double lam = 1.0;
        for (int tries = 0; tries < 8; tries++) {           // damped step
            double xt[3]; for (int k = 0; k < n; k++) xt[k] = x[k] + lam * step[k];
            if (residuals(S, xt, f2)) { double n2 = 0; for (int q = 0; q < n; q++) n2 = fmax(n2, fabs(f2[q])); if (n2 < norm || tries == 7) { memcpy(x, xt, sizeof xt); break; } }
            lam *= 0.5;
        }
    }
    if (!residuals(S, x, f)) return false;
    double norm = 0; for (int q = 0; q < n; q++) norm = fmax(norm, fabs(f[q]));
    return norm < 1e-7;
}
int calc_solve(calc_state_t *s, const char *const *eqs, int neq, uint32_t mask, double sols[][3], int max_sols) {
    sys_t S = { s, eqs, neq, {0}, 0 };
    for (int i = 0; i < CALC_NVARS; i++) if (mask & (1u << i)) { if (S.n == 3) return CALC_SOLVE_TOOMANY; S.idx[S.n++] = i; }
    if (S.n == 0) return CALC_SOLVE_ERR;
    if (neq < S.n) return CALC_SOLVE_UNDER;
    for (int q = 0; q < neq; q++) if (!strchr(eqs[q], '=')) return CALC_SOLVE_ERR;
    bool saved_def[3]; double saved_val[3];
    for (int k = 0; k < S.n; k++) { saved_def[k] = s->defined[S.idx[k]]; saved_val[k] = s->vars[S.idx[k]]; }
    int found = 0, singular = 0;
    static const double starts1[] = {0, 1, -1, 2, -2, 0.5, -0.5, 5, -5, 10, -10, 50, -50, 100, -100, 0.1, -0.1};
    static const double startsN[] = {0.7, -0.6, 3, -3, 10};
    int ns1 = sizeof starts1 / sizeof starts1[0], nsN = sizeof startsN / sizeof startsN[0];
    int total = 1; for (int k = 0; k < S.n; k++) total *= (S.n == 1 ? ns1 : nsN);
    for (int t = 0; t < total && found < max_sols; t++) {
        double x[3]; int tt = t;
        for (int k = 0; k < S.n; k++) { if (S.n == 1) x[k] = starts1[tt % ns1], tt /= ns1; else x[k] = startsN[tt % nsN], tt /= nsN; }
        if (!newton(&S, x)) continue;
        if (jac_singular(&S, x)) { singular++; continue; }
        bool dup = false;
        for (int j = 0; j < found && !dup; j++) { dup = true; for (int k = 0; k < S.n; k++) if (fabs(sols[j][k] - x[k]) > 1e-6 * fmax(1.0, fabs(x[k]))) dup = false; }
        if (dup) continue;
        for (int k = 0; k < S.n; k++) { if (fabs(x[k]) < 1e-12) x[k] = 0; sols[found][k] = x[k]; }
        found++;
    }
    for (int k = 0; k < S.n; k++) { s->defined[S.idx[k]] = saved_def[k]; s->vars[S.idx[k]] = saved_val[k]; }
    if (found == 0 && singular > 0) return CALC_SOLVE_UNDER;      // dependent equations: infinitely many solutions
    // sort by distance from origin so the "nearest" roots come first
    for (int a = 0; a < found; a++) for (int b = a + 1; b < found; b++) {
        double na = 0, nb = 0; for (int k = 0; k < S.n; k++) { na += sols[a][k] * sols[a][k]; nb += sols[b][k] * sols[b][k]; }
        if (nb < na) { double t[3]; memcpy(t, sols[a], sizeof t); memcpy(sols[a], sols[b], sizeof t); memcpy(sols[b], t, sizeof t); }
    }
    return found;
}

// ---------------- formatting ----------------
static void trim_zeros(char *m) {
    if (!strchr(m, '.')) return;
    char *e = m + strlen(m) - 1;
    while (e > m && *e == '0') *e-- = 0;
    if (*e == '.') *e = 0;
}
static void fmt_sci(double v, char *buf, int n) {
    double a = fabs(v); int ex = (int)floor(log10(a)); double m = v / pow(10, ex);
    if (fabs(m) >= 10) { m /= 10; ex++; } if (fabs(m) < 1) { m *= 10; ex--; }
    char mb[24]; snprintf(mb, sizeof mb, "%.9f", m); trim_zeros(mb);
    snprintf(buf, n, "%sE%d", mb, ex);
}
void calc_format(double v, char *buf, int n) {
    if (v == 0) { snprintf(buf, n, "0"); return; }
    double a = fabs(v);
    if (a >= 1e10 || a < 1e-4) { fmt_sci(v, buf, n); return; }
    int ip = (int)floor(log10(a)); if (ip < 0) ip = -1;
    int dec = 9 - ip; if (dec < 0) dec = 0; if (dec > 13) dec = 13;
    snprintf(buf, n, "%.*f", dec, v); trim_zeros(buf);
}
static bool to_fraction(double v, long *num, long *den) {   // continued fractions, den <= 1e6
    double a = fabs(v); long p0 = 0, q0 = 1, p1 = 1, q1 = 0; double x = a;
    for (int it = 0; it < 40; it++) {
        double fl = floor(x); long ai = (long)fl;
        long p2 = ai * p1 + p0, q2 = ai * q1 + q0;
        if (q2 > 1000000) break;
        p0 = p1; q0 = q1; p1 = p2; q1 = q2;
        if (fabs(a - (double)p1 / q1) < 1e-10 * fmax(1.0, a)) { *num = v < 0 ? -p1 : p1; *den = q1; return true; }
        double frac = x - fl; if (frac < 1e-12) break; x = 1.0 / frac;
    }
    return false;
}
void calc_format_form(double v, int form, char *buf, int n) {
    long num, den;
    switch (form) {
        case FORM_SCI: if (v == 0) { snprintf(buf, n, "0"); return; } fmt_sci(v, buf, n); return;
        case FORM_FRAC:
            if (fabs(v) < 1e12 && to_fraction(v, &num, &den)) { if (den == 1) snprintf(buf, n, "%ld", num); else snprintf(buf, n, "%ld/%ld", num, den); return; }
            break;
        case FORM_MIXED:
            if (fabs(v) < 1e12 && to_fraction(v, &num, &den)) {
                long ip = labs(num) / den, rem = labs(num) % den;
                if (den == 1) snprintf(buf, n, "%ld", num);
                else if (ip == 0) snprintf(buf, n, "%s%ld/%ld", num < 0 ? "-" : "", rem, den);
                else snprintf(buf, n, "%s%ld %ld/%ld", num < 0 ? "-" : "", ip, rem, den);
                return;
            }
            break;
    }
    calc_format(v, buf, n);
}
