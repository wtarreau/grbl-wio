/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - grblHAL's settings in the last 8 kB block of the flash (see the
 * linker script), written in manual mode by 512-byte pages.
 *
 * The block is in the second bank (from 256 kB), so the code keeps running
 * from the first one while it is erased and written. The NVM controller's
 * caches are disabled during the operations (SAMD51 erratum), and the CMCC is
 * invalidated afterwards so that the CPU does not read stale data.
 */
#include <string.h>
#include "board.h"
#include "flash.h"
#include "grbl/hal.h"

extern uint8_t _nvs_start[], _nvs_size[];

#define NVS_ADDR	((uint32_t)_nvs_start)
#define PAGE_SIZE	512

static void nvm_wait(void)
{
	while (!NVMCTRL->STATUS.bit.READY)
		;
}

static void nvm_cmd(uint32_t cmd)
{
	NVMCTRL->CTRLB.reg = NVMCTRL_CTRLB_CMDEX_KEY | cmd;
	nvm_wait();
}

bool memcpy_from_flash(uint8_t *dest)
{
	memcpy(dest, _nvs_start, hal.nvs.size);
	return true;
}

bool memcpy_to_flash(uint8_t *source)
{
	uint32_t addr, len = hal.nvs.size, ctrla;
	const uint8_t *src = source;
	bool ok;

	if (!memcmp(source, _nvs_start, len))
		return true;
	if (len > (uint32_t)_nvs_size)
		return false;

	/* the interrupts stay enabled (USB, SysTick): their code is in the
	 * other bank, which remains readable during the operations
	 */
	NVMCTRL->INTFLAG.reg = NVMCTRL_INTFLAG_MASK;
	ctrla = NVMCTRL->CTRLA.reg;
	NVMCTRL->CTRLA.reg = (ctrla & ~NVMCTRL_CTRLA_WMODE_Msk) | NVMCTRL_CTRLA_WMODE_MAN |
		NVMCTRL_CTRLA_CACHEDIS0 | NVMCTRL_CTRLA_CACHEDIS1;
	nvm_wait();

	/* erase the block */
	NVMCTRL->ADDR.reg = NVS_ADDR;
	nvm_cmd(NVMCTRL_CTRLB_CMD_EB);

	/* write page by page, 32 bits at a time into the page buffer */
	for (addr = NVS_ADDR; addr < NVS_ADDR + len; addr += PAGE_SIZE) {
		volatile uint32_t *dst = (volatile uint32_t *)addr;
		uint32_t i, w;

		nvm_cmd(NVMCTRL_CTRLB_CMD_PBC);
		for (i = 0; i < PAGE_SIZE / 4; i++) {
			uint32_t off = addr - NVS_ADDR + 4 * i;

			w = 0xffffffff;
			if (off < len)
				memcpy(&w, src + off, len - off < 4 ? len - off : 4);
			dst[i] = w;
		}
		NVMCTRL->ADDR.reg = addr;
		nvm_cmd(NVMCTRL_CTRLB_CMD_WP);
	}

	NVMCTRL->CTRLA.reg = ctrla;
	nvm_wait();

	/* the CPU cache may hold the old contents: invalidated while off */
	CMCC->CTRL.reg = 0;
	while (CMCC->SR.bit.CSTS)
		;
	CMCC->MAINT0.reg = CMCC_MAINT0_INVALL;
	CMCC->CTRL.reg = CMCC_CTRL_CEN;
	__DSB();
	__ISB();

	ok = !memcmp(source, _nvs_start, len) && !NVMCTRL->INTFLAG.bit.PROGE &&
	     !NVMCTRL->INTFLAG.bit.LOCKE;
	return ok;
}
