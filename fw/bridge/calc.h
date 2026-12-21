#pragma once
#include <stdbool.h>
#include <stdint.h>
// Variables are 26 case-insensitive letters; e and i are reserved constants.
// Extra variables: tau (byte 0xF4) index 26, theta (byte 0xE8) index 27. pi may be written as "pi" or byte 0xF0.
#define CALC_NVARS 28
#define CH_TAU   0xF4
#define CH_THETA 0xE8
#define CH_PI    0xF0
#define CH_DIV   0xF7
#define CH_MUL   0xD7
#define VAR_TAU   26
#define VAR_THETA 27
typedef struct {
    double vars[CALC_NVARS];
    bool defined[CALC_NVARS];
    double ans;
    bool deg;
} calc_state_t;
typedef enum { CALC_OK = 0, CALC_SYNTAX, CALC_MATH, CALC_PAREN, CALC_UNDEF, CALC_COMPLEX } calc_err_t;
enum { FORM_DEC = 0, FORM_FRAC, FORM_MIXED, FORM_SCI, FORM_COUNT };

void calc_init(calc_state_t *s);
static inline int calc_var_index(int c) { c &= 0xFF; if (c >= 'A' && c <= 'Z') return c - 'A'; if (c >= 'a' && c <= 'z') return c - 'a'; if (c == CH_TAU) return VAR_TAU; if (c == CH_THETA) return VAR_THETA; return -1; }
static inline int calc_var_char(int idx) { return idx == VAR_TAU ? CH_TAU : idx == VAR_THETA ? CH_THETA : 'a' + idx; }
static inline bool calc_var_reserved(int idx) { return idx == 'e' - 'a' || idx == 'i' - 'a'; }
// Evaluate expression text (ISO-8859-1: 0xD7 = times, 0xF7 = divide, 0xB2 = squared). errpos = index of error.
calc_err_t calc_eval(calc_state_t *s, const char *expr, double *out, int *errpos);
// bitmask (bit = letter index) of variables referenced in expr; *undef gets the undefined subset
uint32_t calc_vars_used(const calc_state_t *s, const char *expr, uint32_t *undef);
// Solve neq equations "lhs=rhs" for the unknowns in mask (<= 3). Returns number of solutions found (0..max),
// CALC_SOLVE_TOOMANY if > 3 unknowns, CALC_SOLVE_UNDER if fewer equations than unknowns.
#define CALC_SOLVE_TOOMANY (-1)
#define CALC_SOLVE_UNDER   (-2)
#define CALC_SOLVE_ERR     (-3)
int calc_solve(calc_state_t *s, const char *const *eqs, int neq, uint32_t mask, double sols[][3], int max_sols);
void calc_format(double v, char *buf, int n);
void calc_format_form(double v, int form, char *buf, int n);
