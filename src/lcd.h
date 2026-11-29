/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - the Wio Terminal's 320x240 ILI9341 LCD, in landscape with the
 * top keys above. Colors are RGB565.
 */
#ifndef GW_LCD_H
#define GW_LCD_H

#include <stdint.h>

#define LCD_W		320
#define LCD_H		240

#define RGB(r, g, b)	((uint16_t)((((r) & 0xf8) << 8) | (((g) & 0xfc) << 3) | ((b) >> 3)))
#define C_BLACK		RGB(0, 0, 0)
#define C_WHITE		RGB(255, 255, 255)
#define C_GREY		RGB(128, 128, 128)
#define C_RED		RGB(255, 0, 0)
#define C_GREEN		RGB(0, 255, 0)
#define C_BLUE		RGB(0, 0, 255)
#define C_YELLOW	RGB(255, 255, 0)
#define C_CYAN		RGB(0, 255, 255)
#define C_ORANGE	RGB(255, 160, 0)

void lcd_init(void);
void lcd_backlight(int on);
void lcd_fill(int x, int y, int w, int h, uint16_t color);
/* 8x16 font scaled by <scale>; returns the x after the text */
int lcd_text(int x, int y, const char *s, int scale, uint16_t fg, uint16_t bg);

#endif
