/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - the machine's signals on the Wio Terminal's 40-pin header.
 *
 * Proposed layout (header pin, Raspberry Pi name, SAMD51 pin):
 *
 *            3V3  1 |  2  5V
 *                 3 |  4  5V
 *                 5 |  6  GND
 *                 7 |  8
 *            GND  9 | 10
 *   reset    PA02 11 | 12
 *   X step   PB08 13 | 14  GND
 *   X dir    PB09 15 | 16  PA07  steppers enable
 *            GND 17 | 18  PB04  Y step
 *                19 | 20  GND
 *   X limit  PB00 21 | 22  PB05  Y dir
 *   probe    PB03 23 | 24  PB01  Y limit
 *            GND 25 | 26  PA05  air assist (M8, coolant flood)
 *                27 | 28
 *   laser    PB12 29 | 30  GND
 *                31 | 32  PB06  Z step
 *   feed hold PA04 33 | 34  GND
 *                35 | 36  PB07  Z dir
 *   Z limit  PA06 37 | 38  PA21  cycle start
 *            GND 39 | 40
 *
 * All 3.3 V, the inputs are NOT 5 V tolerant. The limits, the probe and the
 * control inputs have the internal pull-ups (switches to GND); the control
 * inputs expect normally open buttons ($14=7) and may stay unconnected. Pins 27/28 (PA13/PA12) are the
 * internal I2C bus of the accelerometer, pins 3/5 the Grove I2C: left free.
 */
#ifndef GW_WIO_MAP_H
#define GW_WIO_MAP_H

#include "board.h"

#define X_STEP_PIN	PB(8)
#define X_DIR_PIN	PB(9)
#define Y_STEP_PIN	PB(4)
#define Y_DIR_PIN	PB(5)
#define Z_STEP_PIN	PB(6)
#define Z_DIR_PIN	PB(7)
#define STEPPERS_EN_PIN	PA(7)

/* the limits are on distinct EIC lines (the line is the pin's EXTINT) */
#define X_LIMIT_PIN	PB(0)		/* EXTINT0 */
#define Y_LIMIT_PIN	PB(1)		/* EXTINT1 */
#define Z_LIMIT_PIN	PA(6)		/* EXTINT6 */
#define X_LIMIT_EIC	0
#define Y_LIMIT_EIC	1
#define Z_LIMIT_EIC	6

#define PROBE_PIN	PB(3)		/* polled */

/* control inputs, on their own EIC lines too */
#define RESET_PIN	PA(2)		/* EXTINT2 */
#define FEED_HOLD_PIN	PA(4)		/* EXTINT4 */
#define CYCLE_START_PIN	PA(21)		/* EXTINT5 */
#define RESET_EIC	2
#define FEED_HOLD_EIC	4
#define CYCLE_START_EIC	5

/* laser PWM: PB12 is TCC0/WO[0] on function G */
#define LASER_PWM_PIN	PB(12)
#define LASER_PWM_FUNC	6
#define LASER_PWM_CC	0

#define COOLANT_FLOOD_PIN PA(5)

#endif
