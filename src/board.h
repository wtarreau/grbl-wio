/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - Wio Terminal board definitions: the on-board devices' pins and
 * a few PORT helpers. The pins are given as (group, bit), group 0 is PORTA.
 */
#ifndef GW_BOARD_H
#define GW_BOARD_H

#include <stdint.h>
#include "sam.h"

#define F_CPU		120000000UL

/* a pin is its group (0=A .. 3=D) times 32 plus its bit */
#define PIN(g, b)	((g) * 32 + (b))
#define PA(b)		PIN(0, b)
#define PB(b)		PIN(1, b)
#define PC(b)		PIN(2, b)
#define PD(b)		PIN(3, b)

#define PIN_GRP(p)	((p) >> 5)
#define PIN_BIT(p)	((p) & 31)
#define PIN_MSK(p)	(1UL << PIN_BIT(p))

/* on-board devices */
#define PIN_LED		PA(15)		/* blue user LED, active high */
#define PIN_BUZZER	PD(11)

/* top keys, active low, named from the left (Seeed names them from the
 * right: its WIO_KEY_A is our C)
 */
#define PIN_KEY_A	PC(28)
#define PIN_KEY_B	PC(27)
#define PIN_KEY_C	PC(26)
#define PIN_5S_UP	PD(20)		/* 5-way switch, active low */
#define PIN_5S_LEFT	PD(12)
#define PIN_5S_RIGHT	PD(9)
#define PIN_5S_DOWN	PD(8)
#define PIN_5S_PRESS	PD(10)

/* ILI9341 LCD on SERCOM7 (peripheral function D) */
#define PIN_LCD_MISO	PB(18)		/* SERCOM7 PAD2 */
#define PIN_LCD_MOSI	PB(19)		/* SERCOM7 PAD3 */
#define PIN_LCD_SCK	PB(20)		/* SERCOM7 PAD1 */
#define PIN_LCD_CS	PB(21)
#define PIN_LCD_DC	PC(6)
#define PIN_LCD_RST	PC(7)
#define PIN_LCD_BL	PC(5)

#define PIN_USB_DM	PA(24)
#define PIN_USB_DP	PA(25)

/* the UF2 bootloader stays when it finds this at the end of the RAM */
#define DBL_TAP_PTR	((volatile uint32_t *)(HSRAM_ADDR + HSRAM_SIZE - 4))
#define DBL_TAP_MAGIC	0xf01669efUL

static inline void pin_set(int p)
{
	PORT->Group[PIN_GRP(p)].OUTSET.reg = PIN_MSK(p);
}

static inline void pin_clr(int p)
{
	PORT->Group[PIN_GRP(p)].OUTCLR.reg = PIN_MSK(p);
}

static inline void pin_write(int p, int v)
{
	if (v)
		pin_set(p);
	else
		pin_clr(p);
}

static inline void pin_toggle(int p)
{
	PORT->Group[PIN_GRP(p)].OUTTGL.reg = PIN_MSK(p);
}

static inline int pin_read(int p)
{
	return !!(PORT->Group[PIN_GRP(p)].IN.reg & PIN_MSK(p));
}

static inline void pin_output(int p, int v)
{
	pin_write(p, v);
	PORT->Group[PIN_GRP(p)].PINCFG[PIN_BIT(p)].reg = 0;
	PORT->Group[PIN_GRP(p)].DIRSET.reg = PIN_MSK(p);
}

/* input, with its pull-up if <pull> > 0, pull-down if < 0 */
static inline void pin_input(int p, int pull)
{
	PORT->Group[PIN_GRP(p)].DIRCLR.reg = PIN_MSK(p);
	if (pull)
		pin_write(p, pull > 0);
	PORT->Group[PIN_GRP(p)].PINCFG[PIN_BIT(p)].reg =
		PORT_PINCFG_INEN | (pull ? PORT_PINCFG_PULLEN : 0);
}

/* hands the pin to peripheral function <fn> (0=A .. 13=N) */
static inline void pin_func(int p, int fn)
{
	PortGroup *g = &PORT->Group[PIN_GRP(p)];
	int b = PIN_BIT(p);

	if (b & 1)
		g->PMUX[b >> 1].bit.PMUXO = fn;
	else
		g->PMUX[b >> 1].bit.PMUXE = fn;
	g->PINCFG[b].reg |= PORT_PINCFG_PMUXEN;
}

/* strong (or normal) output drive, DRVSTR: several times the current at the
 * same levels, faster edges into long cables; also more ringing and emissions
 */
static inline void pin_drive(int p, int strong)
{
	if (strong)
		PORT->Group[PIN_GRP(p)].PINCFG[PIN_BIT(p)].reg |= PORT_PINCFG_DRVSTR;
	else
		PORT->Group[PIN_GRP(p)].PINCFG[PIN_BIT(p)].reg &= ~PORT_PINCFG_DRVSTR;
}

/* clock.c */
void clock_init(void);
uint32_t millis(void);
uint32_t micros(void);
uint64_t micros64(void);
extern void (*systick_hook)(void);	/* called each ms from the SysTick IRQ */
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
void reboot_to_bootloader(void);

#endif
