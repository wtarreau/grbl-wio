/* SPDX-License-Identifier: MIT */
/* grbl-wio - what the driver offers to the user interface */
#ifndef GW_DRIVER_H
#define GW_DRIVER_H

#include <stdbool.h>

/* "show path": caps the laser at the dot level ($34, or 0.1 % if $34 is 0)
 * whatever the program asks, until turned off. Takes effect immediately.
 */
void laser_dot_only(bool on);
bool laser_dot_is_on(void);

#endif
