/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - grblHAL's default settings for a laser engraver.
 *
 * Forced into every file of APP=grbl (-include), before the core's config.h
 * which only defines what is not defined yet. They are what "$RST=$" and a
 * board without saved settings get; saved settings are not changed.
 */
#ifndef GW_GRBL_DEFAULTS_H
#define GW_GRBL_DEFAULTS_H

/* LCD status follows the motion mode of the executing stepper block. */
#define PLANNER_ADD_MOTION_MODE			1

/* USB serial input queued ahead of the G-code parser. */
#define RX_BUFFER_SIZE				4096

/* Short raster blocks can use one segment per pixel. Keep enough ready
 * to cover foreground work such as a blocking LCD field redraw.
 */
#define SEGMENT_BUFFER_SIZE			32

/* Set to 1 to include QStop counters in idle status reports. */
#define WIO_QUEUE_STOP_DIAGNOSTICS		0

/* laser */
#define DEFAULT_LASER_MODE			1	/* $32 */
#define DEFAULT_SPINDLE_RPM_MAX			1000.0f	/* $30: senders' default S max */
#define DEFAULT_SPINDLE_RPM_MIN			0.0f	/* $31 */
#define DEFAULT_SPINDLE_PWM_FREQ		20000	/* $33: the modules' maximum */
#define DEFAULT_SPINDLE_PWM_OFF_VALUE		0.1f	/* $34: the positioning dot */
#define DEFAULT_SPINDLE_PWM_MIN_VALUE		0.0f	/* $35 */
#define DEFAULT_SPINDLE_PWM_MAX_VALUE		100.0f	/* $36 */

/* TMC2209: 2 us step pulses are plenty */
#define DEFAULT_STEP_PULSE_MICROSECONDS		2.0f	/* $0 */

/* reset, feed hold and cycle start (bits 0-2): normally open buttons to GND,
 * so that unconnected inputs, pulled up, read as not pressed
 */
#define DEFAULT_CONTROL_SIGNALS_INVERT_MASK	7	/* $14 */

#endif
