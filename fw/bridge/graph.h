#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "calc.h"
enum { CURVE_FUNC = 0, CURVE_IMPLICIT = 1 };
void graph_init(calc_state_t *cs);
void graph_clear(void);
bool graph_add(const char *expr, int kind, int vvar);       // FUNC: expr in x ; IMPLICIT: "lhs=rhs" in x and vvar
void graph_mark(double x, double y);                        // known solution point
void graph_open(void);                                      // (re)enter graph mode
void graph_draw(void);                                      // full plot redraw (plot area + status bar)
void graph_soft_labels(const char *lab[4]);
// keys: kind values mirror app.c (passed as small ints) ; returns true if consumed
enum { GK_LEFT, GK_RIGHT, GK_BACK, GK_ENTER, GK_TOOLS, GK_MENU, GK_SOFT0, GK_SOFT1, GK_SOFT2, GK_SOFT3, GK_DIGIT };
bool graph_key(int gk, int digit, bool shift, bool *exit_graph);
void graph_touch(uint16_t mask, uint16_t prev);
bool graph_wants_text(const char **prompt);                 // app should route typing into its input line
void graph_submit_text(const char *text);                   // enter pressed while graph_wants_text()
void graph_cancel_text(void);
bool graph_tools_open(void);
int graph_ncurves(void);
void graph_dump(void);
