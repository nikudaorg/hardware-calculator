#pragma once
#include <stdint.h>
#include <stdbool.h>
void app_start(void);
void app_stop(void);
bool app_running(void);
void app_poll(void);
void app_inject_key(int row, int col);
void app_scan_raw(uint64_t *rows_low, uint64_t *cols_low);
const char *app_expr(void);
void app_dump(void);
