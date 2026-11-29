/* SPDX-License-Identifier: MIT */
/* grbl-wio - grblHAL on the Wio Terminal: clocks, then the core's main loop */
#include "board.h"
#include "grbl/grbllib.h"

int main(void)
{
	clock_init();
	NVIC_SetPriority(USB_0_IRQn, 3);
	NVIC_SetPriority(USB_1_IRQn, 3);
	NVIC_SetPriority(USB_2_IRQn, 3);
	NVIC_SetPriority(USB_3_IRQn, 3);
	pin_output(PIN_LED, 1);
	grbl_enter();
	return 0;
}
