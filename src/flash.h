/* SPDX-License-Identifier: MIT */
#ifndef GW_FLASH_H
#define GW_FLASH_H

#include <stdbool.h>
#include <stdint.h>

bool memcpy_from_flash(uint8_t *dest);
bool memcpy_to_flash(uint8_t *source);

#endif
