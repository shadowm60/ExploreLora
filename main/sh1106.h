// Minimal SH1106 128x64 I2C OLED driver with a 5x7 font (21 cols x 8 rows)
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// addr8 is the 8-bit (write) address as printed on the board, e.g. 0x78
esp_err_t sh1106_init(int sda, int scl, uint8_t addr8);
void sh1106_clear(void);
// row 0..7, col in characters 0..20; invert = white background
void sh1106_text(int row, int col, const char *s, bool invert);
void sh1106_flush(void);
// Vertical line at x from y0 to y1 (pixels, 0..63, inclusive)
void sh1106_vline(int x, int y0, int y1);
// Display + internal DC-DC converter on/off (off: panel dark, a few uA)
void sh1106_power(bool on);
