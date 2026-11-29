/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - clocks of the SAMD51, the same tree as Seeed's Arduino core
 * which is known to work on this board:
 *
 *   XOSC32K (crystal)  -> GCLK3   32.768 kHz (RTC, slow peripherals)
 *   DFLL48M (USB CRM)  -> GCLK1   48 MHz     (USB, SERCOMs)
 *   DFLL48M / 48       -> GCLK5   1 MHz      (reference of DPLL0)
 *   DPLL0 x120         -> GCLK0   120 MHz    (CPU, main clock)
 *
 * The DFLL runs in USB clock recovery mode: it is trimmed by the host's
 * start of frames once enumerated, which makes it, and the CPU through
 * DPLL0, as accurate as the host's clock.
 *
 * SysTick counts milliseconds, the DWT's cycle counter gives microseconds.
 */
#include "board.h"

static volatile uint32_t ms_ticks;
static volatile uint32_t cyc_hi, cyc_last;	/* 64-bit extension of CYCCNT */
void (*systick_hook)(void);

void SysTick_Handler(void)
{
	uint32_t c = DWT->CYCCNT;

	/* CYCCNT wraps every 35.8 s, far more than the 1 ms between calls */
	if (c < cyc_last)
		cyc_hi++;
	cyc_last = c;
	ms_ticks++;
	if (systick_hook)
		systick_hook();
}

void clock_init(void)
{
	/* 1) the 32 kHz crystal */
	OSC32KCTRL->XOSC32K.reg = OSC32KCTRL_XOSC32K_ENABLE | OSC32KCTRL_XOSC32K_EN32K |
		OSC32KCTRL_XOSC32K_CGM_XT | OSC32KCTRL_XOSC32K_XTALEN;
	while (!(OSC32KCTRL->STATUS.reg & OSC32KCTRL_STATUS_XOSC32KRDY))
		;

	GCLK->CTRLA.bit.SWRST = 1;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_SWRST)
		;

	GCLK->GENCTRL[3].reg = GCLK_GENCTRL_SRC(GCLK_GENCTRL_SRC_XOSC32K) | GCLK_GENCTRL_GENEN;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_GENCTRL3)
		;

	/* 2) the CPU on the 32k while the DFLL is reconfigured */
	GCLK->GENCTRL[0].reg = GCLK_GENCTRL_SRC(GCLK_GENCTRL_SRC_OSCULP32K) | GCLK_GENCTRL_GENEN;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_GENCTRL0)
		;

	/* 3) DFLL48M, open loop then USB clock recovery */
	OSCCTRL->DFLLCTRLA.reg = 0;
	OSCCTRL->DFLLMUL.reg = OSCCTRL_DFLLMUL_CSTEP(1) | OSCCTRL_DFLLMUL_FSTEP(1) | OSCCTRL_DFLLMUL_MUL(0);
	while (OSCCTRL->DFLLSYNC.reg & OSCCTRL_DFLLSYNC_DFLLMUL)
		;
	OSCCTRL->DFLLCTRLB.reg = 0;
	while (OSCCTRL->DFLLSYNC.reg & OSCCTRL_DFLLSYNC_DFLLCTRLB)
		;
	OSCCTRL->DFLLCTRLA.reg |= OSCCTRL_DFLLCTRLA_ENABLE;
	while (OSCCTRL->DFLLSYNC.reg & OSCCTRL_DFLLSYNC_ENABLE)
		;
	OSCCTRL->DFLLVAL.reg = OSCCTRL->DFLLVAL.reg;
	while (OSCCTRL->DFLLSYNC.bit.DFLLVAL)
		;
	OSCCTRL->DFLLCTRLB.reg = OSCCTRL_DFLLCTRLB_WAITLOCK | OSCCTRL_DFLLCTRLB_CCDIS |
		OSCCTRL_DFLLCTRLB_USBCRM;
	while (!OSCCTRL->STATUS.bit.DFLLRDY)
		;

	GCLK->GENCTRL[5].reg = GCLK_GENCTRL_SRC(GCLK_GENCTRL_SRC_DFLL_Val) | GCLK_GENCTRL_GENEN |
		GCLK_GENCTRL_DIV(48);
	while (GCLK->SYNCBUSY.bit.GENCTRL5)
		;

	/* 4) DPLL0 at 120 MHz from the 1 MHz (LBYPASS: rev A erratum) */
	GCLK->PCHCTRL[OSCCTRL_GCLK_ID_FDPLL0].reg = GCLK_PCHCTRL_CHEN | GCLK_PCHCTRL_GEN_GCLK5;
	OSCCTRL->Dpll[0].DPLLRATIO.reg = OSCCTRL_DPLLRATIO_LDRFRAC(0) |
		OSCCTRL_DPLLRATIO_LDR(F_CPU / 1000000 - 1);
	while (OSCCTRL->Dpll[0].DPLLSYNCBUSY.bit.DPLLRATIO)
		;
	OSCCTRL->Dpll[0].DPLLCTRLB.reg = OSCCTRL_DPLLCTRLB_REFCLK_GCLK | OSCCTRL_DPLLCTRLB_LBYPASS;
	OSCCTRL->Dpll[0].DPLLCTRLA.reg = OSCCTRL_DPLLCTRLA_ENABLE;
	while (!OSCCTRL->Dpll[0].DPLLSTATUS.bit.CLKRDY || !OSCCTRL->Dpll[0].DPLLSTATUS.bit.LOCK)
		;

	/* 5) 48 MHz generator, then the CPU on DPLL0 */
	GCLK->GENCTRL[1].reg = GCLK_GENCTRL_SRC(GCLK_GENCTRL_SRC_DFLL_Val) | GCLK_GENCTRL_IDC |
		GCLK_GENCTRL_GENEN;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_GENCTRL1)
		;

	GCLK->GENCTRL[0].reg = GCLK_GENCTRL_SRC(GCLK_GENCTRL_SRC_DPLL0_Val) | GCLK_GENCTRL_IDC |
		GCLK_GENCTRL_GENEN;
	while (GCLK->SYNCBUSY.reg & GCLK_SYNCBUSY_GENCTRL0)
		;

	MCLK->CPUDIV.reg = MCLK_CPUDIV_DIV_DIV1;
	SUPC->VREG.bit.SEL = 0;		/* LDO */

	/* the cache: flash writes must invalidate it (CMCC->MAINT0) */
	CMCC->CTRL.reg = CMCC_CTRL_CEN;

	/* cycle counter for micros() */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	SysTick_Config(F_CPU / 1000);
	NVIC_SetPriority(SysTick_IRQn, (1 << __NVIC_PRIO_BITS) - 1);
}

uint32_t millis(void)
{
	return ms_ticks;
}

uint64_t micros64(void)
{
	uint32_t prim = __get_PRIMASK(), c, hi;

	__disable_irq();
	c = DWT->CYCCNT;
	hi = cyc_hi;
	if (c < cyc_last)	/* wrapped since the last tick */
		hi++;
	__set_PRIMASK(prim);
	return (((uint64_t)hi << 32) | c) / (F_CPU / 1000000);
}

uint32_t micros(void)
{
	return (uint32_t)micros64();
}

void delay_us(uint32_t us)
{
	uint32_t start = DWT->CYCCNT;
	uint32_t cycles = us * (F_CPU / 1000000);

	while (DWT->CYCCNT - start < cycles)
		;
}

void delay_ms(uint32_t ms)
{
	uint32_t start = ms_ticks;

	while (ms_ticks - start < ms)
		;
}

void reboot_to_bootloader(void)
{
	__disable_irq();
	*DBL_TAP_PTR = DBL_TAP_MAGIC;
	NVIC_SystemReset();
}
