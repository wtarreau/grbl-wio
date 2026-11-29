/* SPDX-License-Identifier: MIT */
/* grbl-wio - the top keys and the 5-way switch, active low with pull-ups */
#include "board.h"
#include "keys.h"

static const struct {
	uint8_t pin;
	uint8_t key;
} keymap[] = {
	{ PIN_KEY_A,    KEY_A     },
	{ PIN_KEY_B,    KEY_B     },
	{ PIN_KEY_C,    KEY_C     },
	{ PIN_5S_UP,    KEY_UP    },
	{ PIN_5S_DOWN,  KEY_DOWN  },
	{ PIN_5S_LEFT,  KEY_LEFT  },
	{ PIN_5S_RIGHT, KEY_RIGHT },
	{ PIN_5S_PRESS, KEY_PRESS },
};

#define NKEYS	(sizeof(keymap) / sizeof(keymap[0]))

void keys_init(void)
{
	unsigned i;

	for (i = 0; i < NKEYS; i++)
		pin_input(keymap[i].pin, 1);
}

uint32_t keys_raw(void)
{
	uint32_t k = 0;
	unsigned i;

	for (i = 0; i < NKEYS; i++)
		if (!pin_read(keymap[i].pin))
			k |= keymap[i].key;
	return k;
}
