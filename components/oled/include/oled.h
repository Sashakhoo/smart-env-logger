/*
 * oled.h - minimal SSD1306 128x64 I2C text driver (6x8 font, 21 x 8 chars)
 * NOT thread-safe by design: each question protects it with its own mutex
 * when more than one task writes, as required by the brief.
 */
#pragma once
#include "esp_err.h"

#define OLED_I2C_ADDR     0x3C
#define OLED_COLS         21
#define OLED_LINES        8
/* 1 = also echo every OLED line to the PC terminal (handy if the OLED
 *     is not connected; the brief allows terminal output instead). */
#ifndef OLED_MIRROR_CONSOLE
#define OLED_MIRROR_CONSOLE 0
#endif

esp_err_t oled_init(void);
void oled_clear(void);
/* Print text on one line (0..7), padded/truncated to 21 chars */
void oled_print_line(int line, const char *text);
/* Print text starting at a line, wrapping over at most max_lines lines */
void oled_print_wrapped(int line, const char *text, int max_lines);
