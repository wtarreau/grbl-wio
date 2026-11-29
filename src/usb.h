/* SPDX-License-Identifier: MIT */
#ifndef USB_H
#define USB_H

#include <stdbool.h>

void usb_init(void);
/* weak, called on DTR/RTS changes */
void usb_line_state(bool dtr, bool rts);

#endif
