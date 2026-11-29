/* SPDX-License-Identifier: MIT */
/* grbl-wio - the top keys and the 5-way switch, as a bit mask of KEY_* */
#ifndef GW_KEYS_H
#define GW_KEYS_H

#include <stdint.h>

#define KEY_A		0x01	/* top keys, from the left */
#define KEY_B		0x02
#define KEY_C		0x04
#define KEY_UP		0x08
#define KEY_DOWN	0x10
#define KEY_LEFT	0x20
#define KEY_RIGHT	0x40
#define KEY_PRESS	0x80

void keys_init(void);
/* the keys pressed now, not debounced */
uint32_t keys_raw(void);

#endif
