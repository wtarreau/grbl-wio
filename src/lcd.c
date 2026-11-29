/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - ILI9341 LCD on SERCOM7 in SPI master mode, write only. The
 * initialization sequence is espux's (platform/esp/lcd_ili9341.c), as is
 * the 8x16 CP437 font (lib/font8x16.c).
 *
 * The transfers are polled for now: the callers only draw small areas
 * (text fields) from the main loop, never from an interrupt.
 */
#include <stddef.h>
#include "board.h"
#include "lcd.h"
#include "espux_font.h"

#define SPI		SERCOM7->SPI
/* SCK = 48 MHz / (2 * (BAUD + 1)) */
#define SPI_BAUD	0		/* 24 MHz */
/* landscape, the top keys above: MX | MY | MV | BGR, like TFT_eSPI's
 * rotation 3 that Seeed's examples use
 */
#define MADCTL		0xe8

static const uint8_t init_seq[] = {
	0x01, 0x80,                                  /* software reset */
	0xef, 3, 0x03, 0x80, 0x02,
	0xcf, 3, 0x00, 0xc1, 0x30,                   /* power control B */
	0xed, 4, 0x64, 0x03, 0x12, 0x81,             /* power on sequence */
	0xe8, 3, 0x85, 0x00, 0x78,                   /* driver timing A */
	0xcb, 5, 0x39, 0x2c, 0x00, 0x34, 0x02,       /* power control A */
	0xf7, 1, 0x20,                               /* pump ratio */
	0xea, 2, 0x00, 0x00,                         /* driver timing B */
	0xc0, 1, 0x23,                               /* power control 1 */
	0xc1, 1, 0x10,                               /* power control 2 */
	0xc5, 2, 0x3e, 0x28,                         /* VCOM control 1 */
	0xc7, 1, 0x86,                               /* VCOM control 2 */
	0x3a, 1, 0x55,                               /* 16 bits per pixel */
	0xb1, 2, 0x00, 0x18,                         /* frame rate */
	0xb6, 3, 0x08, 0x82, 0x27,                   /* display function */
	0xf2, 1, 0x00,                               /* 3 gamma off */
	0x26, 1, 0x01,                               /* gamma curve */
	0xe0, 15, 0x0f, 0x31, 0x2b, 0x0c, 0x0e, 0x08, 0x4e, 0xf1,
	          0x37, 0x07, 0x10, 0x03, 0x0e, 0x09, 0x00,
	0xe1, 15, 0x00, 0x0e, 0x14, 0x03, 0x11, 0x07, 0x31, 0xc1,
	          0x48, 0x08, 0x0f, 0x0c, 0x31, 0x36, 0x0f,
	0x11, 0x80,                                  /* sleep out */
	0x29, 0,                                     /* display on */
};

static int spi_sent;		/* something was written: TXC will come */

static inline void spi_put(uint8_t b)
{
	while (!SPI.INTFLAG.bit.DRE)
		;
	SPI.DATA.reg = b;	/* also clears TXC */
	spi_sent = 1;
}

/* waits for the last bit to be out, before DC or CS change. TXC is only
 * set after a transfer, never at reset.
 */
static inline void spi_wait(void)
{
	if (!spi_sent)
		return;
	while (!SPI.INTFLAG.bit.TXC)
		;
	spi_sent = 0;
}

static void cmd(uint8_t c, const uint8_t *data, int len)
{
	spi_wait();
	pin_clr(PIN_LCD_DC);
	spi_put(c);
	spi_wait();
	pin_set(PIN_LCD_DC);
	while (len-- > 0)
		spi_put(*data++);
}

/* the rectangle where the next pixels go, DC left high for them */
static void window(int x, int y, int w, int h)
{
	uint8_t a[4];

	a[0] = x >> 8, a[1] = x, a[2] = (x + w - 1) >> 8, a[3] = x + w - 1;
	cmd(0x2a, a, 4);
	a[0] = y >> 8, a[1] = y, a[2] = (y + h - 1) >> 8, a[3] = y + h - 1;
	cmd(0x2b, a, 4);
	cmd(0x2c, NULL, 0);
}

static inline void pixel(uint16_t c)
{
	spi_put(c >> 8);
	spi_put(c);
}

static int clip(int *x, int *y, int *w, int *h)
{
	if (*x < 0)
		*w += *x, *x = 0;
	if (*y < 0)
		*h += *y, *y = 0;
	if (*x + *w > LCD_W)
		*w = LCD_W - *x;
	if (*y + *h > LCD_H)
		*h = LCD_H - *y;
	return *w > 0 && *h > 0;
}

void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
	int n;

	if (!clip(&x, &y, &w, &h))
		return;
	window(x, y, w, h);
	for (n = w * h; n > 0; n--)
		pixel(color);
}

int lcd_text(int x, int y, const char *s, int scale, uint16_t fg, uint16_t bg)
{
	int w = 8 * scale, h = 16 * scale;
	int row, col, i, j;

	for (; *s; s++, x += w) {
		const uint8_t *g = &ux_font8x16[(uint8_t)*s * 16];

		if (x < 0 || x + w > LCD_W || y < 0 || y + h > LCD_H)
			continue;
		window(x, y, w, h);
		for (row = 0; row < 16; row++)
			for (j = 0; j < scale; j++)
				for (col = 0; col < 8; col++)
					for (i = 0; i < scale; i++)
						pixel(g[row] & (0x80 >> col) ? fg : bg);
	}
	return x;
}

void lcd_backlight(int on)
{
	pin_write(PIN_LCD_BL, on);
}

void lcd_init(void)
{
	const uint8_t *p = init_seq;

	pin_output(PIN_LCD_BL, 0);
	pin_output(PIN_LCD_CS, 1);
	pin_output(PIN_LCD_DC, 1);
	pin_output(PIN_LCD_RST, 1);

	/* SERCOM7 core clock: 48 MHz from GCLK1 */
	GCLK->PCHCTRL[SERCOM7_GCLK_ID_CORE].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
	MCLK->APBDMASK.reg |= MCLK_APBDMASK_SERCOM7;

	SPI.CTRLA.bit.SWRST = 1;
	while (SPI.SYNCBUSY.bit.SWRST)
		;
	/* master, mode 0, MSB first, DO on PAD3, SCK on PAD1, DI on PAD2 */
	SPI.CTRLA.reg = SERCOM_SPI_CTRLA_MODE(3) | SERCOM_SPI_CTRLA_DOPO(2) | SERCOM_SPI_CTRLA_DIPO(2);
	SPI.CTRLB.reg = 0;		/* 8 bits, receiver off */
	while (SPI.SYNCBUSY.bit.CTRLB)
		;
	SPI.BAUD.reg = SPI_BAUD;
	SPI.CTRLA.bit.ENABLE = 1;
	while (SPI.SYNCBUSY.bit.ENABLE)
		;

	pin_func(PIN_LCD_MOSI, 3);
	pin_func(PIN_LCD_SCK, 3);

	/* hardware reset */
	pin_clr(PIN_LCD_RST);
	delay_ms(10);
	pin_set(PIN_LCD_RST);
	delay_ms(120);

	/* the display is the only device on this bus: CS stays low */
	pin_clr(PIN_LCD_CS);
	while (p < init_seq + sizeof(init_seq)) {
		int n = p[1] & 0x7f;

		cmd(p[0], p + 2, n);
		if (p[1] & 0x80) {
			spi_wait();
			delay_ms(120);
		}
		p += 2 + n;
	}
	cmd(0x36, (const uint8_t[]){ MADCTL }, 1);
	lcd_fill(0, 0, LCD_W, LCD_H, C_BLACK);
	spi_wait();
	lcd_backlight(1);
}
