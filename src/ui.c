/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - the user interface: the LCD's status screen and the keys.
 *
 * Screen: machine state, work position, jog step, overrides, feed rate and
 * laser power. The background turns red while "show path" is on.
 *
 * Keys:
 *   5-way up/down/left/right  jog Y+/Y-/X-/X+ (Idle or Jog states)
 *                             - step sizes: one step per press (up to 3 mm
 *                               or 3 steps queued), repeated while held,
 *                               and the release of a held key stops at once
 *                             - "cont": moves while held, stops on release
 *                             - a key against the current motion of its
 *                               axis stops everything dead (no deceleration)
 *   5-way press               Idle: next jog step size
 *                             Run: feed hold, Hold: resume
 *                             Alarm: held 1 s, unlock ($X)
 *   A (left)                  "show path": laser capped at the dot level
 *   B (middle)                feed override 100% <-> 50%
 *   C (right)                 laser power override 100% <-> 50%
 *
 * Everything runs from grblHAL's realtime hook, in the foreground. The
 * keys are sampled every 5 ms; the screen gets at most one changed field per
 * 20 ms so that the foreground never stops for more than a few ms.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "board.h"
#include "keys.h"
#include "lcd.h"
#include "ui.h"
#include "driver.h"
#include "grbl/hal.h"
#include "grbl/state_machine.h"
#include "grbl/system.h"
#include "grbl/gcode.h"
#include "grbl/stepper.h"
#include "grbl/spindle_control.h"
#include "grbl/planner.h"
#include "grbl/protocol.h"

#define KEY_SCAN_MS	5
#define KEY_STABLE	3		/* samples: 15 ms debounce */
#define REPEAT_DELAY_MS	400
#define REPEAT_MS	150
#define LONG_PRESS_MS	1000
#define FIELD_MS	20

#define KEYS_JOG	(KEY_UP | KEY_DOWN | KEY_LEFT | KEY_RIGHT)

/* jog step sizes in mm (0 = continuous) and their feed rates in mm/min */
static const struct {
	float step, feed;
	const char *name;
} jog_steps[] = {
	{ 0.01f,  100.0f, "0.01mm" },
	{ 0.1f,   300.0f, "0.1mm" },
	{ 1.0f,  1000.0f, "1mm" },
	{ 10.0f, 3000.0f, "10mm" },
	{ 0.0f,  2000.0f, "cont" },
};
#define JOG_STEPS	(sizeof(jog_steps) / sizeof(jog_steps[0]))
#define JOG_CONT_DIST	1000.0f		/* stopped by the release, or soft limits */
#define JOG_MAX_QUEUED_MM 3.0f		/* distance that taps may queue... */
#define JOG_MIN_QUEUED	3		/* ...but at least this many steps */
#define JOG_STOP_GRACE_MS 300		/* no reverse jog that soon after a stop */

enum { F_STATE, F_X, F_Y, F_Z, F_JOG, F_OVR, F_FEED, F_POWER, F_COUNT };

static const struct {
	int16_t x, y;
	uint8_t scale, width;
} field_pos[F_COUNT] = {
	[F_STATE] = { 200,   2, 2, 7 },
	[F_X]     = {  40,  38, 3, 9 },
	[F_Y]     = {  40,  88, 3, 9 },
	[F_Z]     = {  40, 138, 3, 9 },
	[F_JOG]   = {  48, 192, 1, 6 },
	[F_OVR]   = { 152, 192, 1, 20 },
	[F_FEED]  = {  32, 216, 1, 6 },
	[F_POWER] = { 200, 216, 1, 6 },
};

static on_execute_realtime_ptr on_execute_realtime;
static char shown[F_COUNT][32];
static uint16_t bg = C_BLACK;
static unsigned jog_idx = 2;		/* 1 mm */
static int next_field;

/* ----- keys ----- */

static struct {
	uint32_t last_scan;
	uint32_t raw, stable;		/* last sample, debounced state */
	uint8_t count;
	uint32_t pressed_at, repeat_at;
	bool long_done;
	bool cont_jog;			/* a continuous jog is running */
	bool repeating;			/* the held key's step jogs repeat */
	bool stopped;			/* this press stopped a jog: no repeat */
} kb;

/* the directions of the jogs sent since the motion started (-1, 0, 1) */
static int8_t jog_dx, jog_dy;
static int8_t stop_dx, stop_dy;		/* those of the last forced stop */
static uint32_t jog_sent_at, jog_stopped_at = -JOG_STOP_GRACE_MS;

static bool jog_allowed(void)
{
	sys_state_t st = state_get();

	return st == STATE_IDLE || st == STATE_JOG;
}

/* sends a jog for the direction keys in <k>; false if not accepted */
static bool jog_send(uint32_t k)
{
	char cmd[64];
	float d = jog_steps[jog_idx].step;
	float dx = 0, dy = 0;

	if (d == 0.0f)
		d = JOG_CONT_DIST;
	if (k & KEY_RIGHT)
		dx = d;
	if (k & KEY_LEFT)
		dx = -d;
	if (k & KEY_UP)
		dy = d;
	if (k & KEY_DOWN)
		dy = -d;
	if (dx == 0 && dy == 0)
		return false;
	snprintf(cmd, sizeof(cmd), "$J=G91G21X%.3fY%.3fF%.0f", (double)dx, (double)dy,
		 (double)jog_steps[jog_idx].feed);
	if (!grbl.enqueue_gcode(cmd))
		return false;
	if (dx)
		jog_dx = dx > 0 ? 1 : -1;
	if (dy)
		jog_dy = dy > 0 ? 1 : -1;
	jog_sent_at = millis();
	return true;
}

/* Stops the jog, dropping what is queued: with the deceleration, or dead
 * (<hard>) without it. The hard stop does what the core does at the end of
 * a jog cancel's deceleration, at once: the stepper stops between two
 * steps, the planner and the stepper's buffers are emptied and the
 * positions are taken from the steps actually output, so they stay right
 * unless the motors skip from the abrupt stop. Called from the realtime
 * hook: a jog being planned there is dropped by the jog cancel.
 */
static void jog_stop(bool hard)
{
	grbl.enqueue_realtime_command(CMD_JOG_CANCEL);
	if (hard && state_get() == STATE_JOG) {
		hal.irq_disable();
		st_reset();		/* stops the step timer first */
		hal.irq_enable();
		plan_reset();
		sync_position();
		sys.step_control.flags = 0;
		state_set(STATE_IDLE);
	}
	stop_dx = jog_dx, stop_dy = jog_dy;
	jog_dx = jog_dy = 0;
	kb.cont_jog = kb.repeating = false;
	jog_stopped_at = millis();
}

/* moves queued in the planner (the empty buffer is the largest value) */
static unsigned planner_queued(void)
{
	static uint_fast16_t avail_max;
	uint_fast16_t avail = plan_get_block_buffer_available();

	if (avail > avail_max)
		avail_max = avail;
	return avail_max - avail;
}

/* a direction key pressed: a key against the current motion of its axis
 * stops everything, the others queue a jog
 */
static void jog_key_pressed(uint32_t k)
{
	/* nothing moving nor about to: the old directions are void (a jog
	 * just sent may not have started yet, hence the delay)
	 */
	if (state_get() != STATE_JOG && !planner_queued() && millis() - jog_sent_at > 200)
		jog_dx = jog_dy = 0;

	if (((k & KEY_LEFT) && jog_dx > 0) || ((k & KEY_RIGHT) && jog_dx < 0) ||
	    ((k & KEY_DOWN) && jog_dy > 0) || ((k & KEY_UP) && jog_dy < 0)) {
		jog_stop(true);		/* emergency: no deceleration */
		kb.stopped = true;
		return;
	}
	/* rocking the 5-way from one side to the other releases the first key
	 * (which may just have stopped the motion) right before pressing the
	 * other: that opposite press is part of the stop
	 */
	if (millis() - jog_stopped_at < JOG_STOP_GRACE_MS &&
	    (((k & KEY_LEFT) && stop_dx > 0) || ((k & KEY_RIGHT) && stop_dx < 0) ||
	     ((k & KEY_DOWN) && stop_dy > 0) || ((k & KEY_UP) && stop_dy < 0))) {
		kb.stopped = true;
		return;
	}
	if (!jog_allowed())
		return;
	if (jog_steps[jog_idx].step == 0.0f)
		kb.cont_jog = jog_send(k);
	else {
		/* taps must never be lost, but must not queue a long way either */
		unsigned max = (unsigned)(JOG_MAX_QUEUED_MM / jog_steps[jog_idx].step);

		if (planner_queued() < (max > JOG_MIN_QUEUED ? max : JOG_MIN_QUEUED))
			jog_send(k);
	}
}

static void override_toggle(bool feed)
{
	spindle_ptrs_t *sp;
	override_t cur;
	int i;

	if (feed)
		cur = sys.override.feed_rate;
	else {
		sp = spindle_get(-1);
		if (!sp || !sp->param)
			return;
		cur = sp->param->override_pct;
	}
	if (cur != 100) {
		grbl.enqueue_realtime_command(feed ? CMD_OVERRIDE_FEED_RESET : CMD_OVERRIDE_SPINDLE_RESET);
		return;
	}
	/* 5 coarse steps of 10 % */
	for (i = 0; i < 5; i++)
		grbl.enqueue_realtime_command(feed ? CMD_OVERRIDE_FEED_COARSE_MINUS :
						     CMD_OVERRIDE_SPINDLE_COARSE_MINUS);
}

static void redraw_all(void);

static void key_pressed(uint32_t k)
{
	sys_state_t st = state_get();

	if (k & KEYS_JOG)
		jog_key_pressed(k);
	if (k & KEY_PRESS) {
		if (st == STATE_IDLE || st == STATE_JOG)
			jog_idx = (jog_idx + 1) % JOG_STEPS;
		else if (st == STATE_CYCLE)
			grbl.enqueue_realtime_command(CMD_FEED_HOLD);
		else if (st == STATE_HOLD)
			grbl.enqueue_realtime_command(CMD_CYCLE_START);
	}
	if (k & KEY_A) {
		laser_dot_only(!laser_dot_is_on());
		bg = laser_dot_is_on() ? RGB(112, 0, 0) : C_BLACK;
		redraw_all();
	}
	if (k & KEY_B)
		override_toggle(true);
	if (k & KEY_C)
		override_toggle(false);
}

/* releasing a continuous jog, or step jogs that were repeating, stops the
 * motion at once; a single tap's step is completed
 */
static void key_released(uint32_t k)
{
	if ((k & KEYS_JOG) && (kb.cont_jog || kb.repeating))
		jog_stop(false);
}

static void key_held(uint32_t k, uint32_t held_ms)
{
	/* Step jogs repeat while held, but only once the previous step is
	 * almost done: they must not pile up and go on after the release.
	 */
	if ((k & KEYS_JOG) && jog_steps[jog_idx].step != 0.0f &&
	    !kb.stopped && held_ms >= REPEAT_DELAY_MS && millis() - kb.repeat_at >= REPEAT_MS &&
	    jog_allowed() && planner_queued() <= 1) {
		kb.repeat_at = millis();
		if (jog_send(k))
			kb.repeating = true;
	}
	if ((k & KEY_PRESS) && held_ms >= LONG_PRESS_MS && !kb.long_done) {
		kb.long_done = true;
		if (state_get() == STATE_ALARM)
			grbl.enqueue_gcode("$X");
	}
}

static void keys_scan(void)
{
	uint32_t now = millis(), k, changed;

	if (now - kb.last_scan < KEY_SCAN_MS)
		return;
	kb.last_scan = now;

	k = keys_raw();
	if (k != kb.raw) {
		kb.raw = k;
		kb.count = 0;
		return;
	}
	if (kb.count < KEY_STABLE && ++kb.count == KEY_STABLE) {
		changed = k ^ kb.stable;
		if (changed) {
			uint32_t released = changed & kb.stable;
			uint32_t pressed = changed & k;

			kb.stable = k;
			if (released)
				key_released(released);
			if (pressed) {
				kb.pressed_at = kb.repeat_at = now;
				kb.long_done = kb.stopped = false;
				key_pressed(pressed);
			}
		}
	}
	if (kb.stable)
		key_held(kb.stable, now - kb.pressed_at);
}

/* ----- screen ----- */

static const char *state_name(sys_state_t s)
{
	switch (s) {
	case STATE_IDLE:	return "Idle";
	case STATE_CYCLE:
		return st_is_stepping() && st_get_motion_mode() == MotionMode_Seek ? "Seek" : "Run";
	case STATE_HOLD:	return "Hold";
	case STATE_JOG:		return "Jog";
	case STATE_HOMING:	return "Home";
	case STATE_ESTOP:
	case STATE_ALARM:	return "Alarm";
	case STATE_CHECK_MODE:	return "Check";
	case STATE_SAFETY_DOOR:	return "Door";
	case STATE_SLEEP:	return "Sleep";
	case STATE_TOOL_CHANGE:	return "Tool";
	default:		return "?";
	}
}

static uint16_t state_color(sys_state_t s)
{
	switch (s) {
	case STATE_IDLE:	return C_GREEN;
	case STATE_CYCLE:
	case STATE_JOG:
	case STATE_HOMING:	return C_CYAN;
	case STATE_HOLD:
	case STATE_SAFETY_DOOR:	return C_YELLOW;
	case STATE_ESTOP:
	case STATE_ALARM:	return C_RED;
	default:		return C_WHITE;
	}
}

/* the text of field <f>, exactly its width */
static void field_text(int f, char *buf)
{
	char tmp[32];
	float pos[N_AXIS];
	spindle_ptrs_t *sp = spindle_get(-1);
	bool sp_ok = sp && sp->param;
	sys_state_t st = state_get();

	switch (f) {
	case F_STATE:
		snprintf(tmp, sizeof(tmp), "%s", state_name(st));
		break;
	case F_X:
	case F_Y:
	case F_Z:
		system_convert_array_steps_to_mpos(pos, sys.position);
		snprintf(tmp, sizeof(tmp), "%9.2f", (double)(pos[f - F_X] - gc_get_offset(f - F_X, true)));
		break;
	case F_JOG:
		snprintf(tmp, sizeof(tmp), "%s", jog_steps[jog_idx].name);
		break;
	case F_OVR:
		snprintf(tmp, sizeof(tmp), "feed %3u%%  pwr %3u%%", (unsigned)sys.override.feed_rate,
			 sp_ok ? (unsigned)sp->param->override_pct : 100);
		break;
	case F_FEED:
		snprintf(tmp, sizeof(tmp), "%6.0f", (double)st_get_realtime_rate());
		break;
	case F_POWER:
		snprintf(tmp, sizeof(tmp), "%6.0f",
			 sp_ok && sp->get_state(sp).on ? (double)sp->param->rpm_overridden : 0.0);
		break;
	default:
		tmp[0] = 0;
	}
	/* pad or cut to the field's width: nothing may spill over */
	snprintf(buf, field_pos[f].width + 1, "%-*s", field_pos[f].width, tmp);
}

static void draw_field(int f, const char *text)
{
	uint16_t fg = C_WHITE, fbg = bg;

	if (f == F_STATE) {
		fg = state_color(state_get());
		fbg = C_BLUE;
	} else if (f == F_OVR && strstr(text, " 50%"))
		fg = C_YELLOW;
	lcd_text(field_pos[f].x, field_pos[f].y, text, field_pos[f].scale, fg, fbg);
}

static void redraw_all(void)
{
	lcd_fill(0, 36, LCD_W, LCD_H - 36, bg);
	lcd_fill(0, 0, LCD_W, 36, C_BLUE);
	lcd_text(8, 10, laser_dot_is_on() ? "SHOW PATH" : "grblHAL", 1,
		 laser_dot_is_on() ? C_YELLOW : C_WHITE, C_BLUE);
	lcd_text(8, field_pos[F_X].y + 8, "X", 2, C_GREY, bg);
	lcd_text(8, field_pos[F_Y].y + 8, "Y", 2, C_GREY, bg);
	lcd_text(8, field_pos[F_Z].y + 8, "Z", 2, C_GREY, bg);
	lcd_text(8, 192, "jog", 1, C_GREY, bg);
	lcd_text(8, 216, "F", 1, C_GREY, bg);
	lcd_text(176, 216, "S", 1, C_GREY, bg);
	memset(shown, 0, sizeof(shown));	/* everything is drawn again */
}

static void ui_poll(uint_fast16_t state)
{
	static bool busy;
	static uint32_t last_field;
	char buf[32];
	int i;

	on_execute_realtime(state);
	if (busy)
		return;
	busy = true;

	keys_scan();

	if (millis() - last_field >= FIELD_MS) {
		last_field = millis();
		/* the next field whose text changed, one per call */
		for (i = 0; i < F_COUNT; i++) {
			int f = (next_field + i) % F_COUNT;

			field_text(f, buf);
			if (strcmp(buf, shown[f])) {
				strcpy(shown[f], buf);
				draw_field(f, buf);
				next_field = (f + 1) % F_COUNT;
				break;
			}
		}
	}
	busy = false;
}

void ui_init(void)
{
	keys_init();
	lcd_init();
	redraw_all();
	on_execute_realtime = grbl.on_execute_realtime;
	grbl.on_execute_realtime = ui_poll;
}
