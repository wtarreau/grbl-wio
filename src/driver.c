/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * grbl-wio - grblHAL driver for the Wio Terminal (ATSAMD51P19A).
 *
 * Parts of it (the PWM spindle functions, the stepper and settings logic)
 * follow grblHAL's drivers: Copyright (c) 2019-2026 Terje Io, GPLv3 or
 * later. This file is therefore under the same license.
 *
 * Written for the current grblHAL core after the SAMD21 driver (same family
 * of peripherals) and the STM32F1xx driver (current HAL API), both by
 * Terje Io, but kept to what a laser engraver needs: 3 axes on fixed pins
 * (wio_map.h), limit switches, a probe, a PWM laser, air assist.
 *
 * Timers, all clocked from GCLK1 (48 MHz):
 *   TC2+TC3  32-bit stepper timer at 24 MHz (MFRQ, CC0 is the period)
 *   TC4      16-bit one-shot step pulse timer at 48 MHz
 *   TCC0     laser PWM on PB12 (WO[0]), 24-bit period
 *
 * Interrupt priorities (3 bits): step pulse 0, stepper 1, limits 2, USB 3,
 * SysTick 7.
 */
#include <math.h>
#include <string.h>
#include "board.h"
#include "wio_map.h"
#include "flash.h"
#include "usb_serial.h"
#include "ui.h"
#include "driver.h"
#include "grbl/hal.h"
#include "grbl/protocol.h"
#include "grbl/task.h"
#include "grbl/state_machine.h"
#include "grbl/machine_limits.h"
#include "grbl/nvs_buffer.h"
#include "grbl/stepper.h"

#define GCLK_TIMERS_HZ		48000000UL
#define STEPPER_TIMER_HZ	(GCLK_TIMERS_HZ / 2)
#define PULSE_TICKS_US		(GCLK_TIMERS_HZ / 1000000UL)

#define STEP_PULSE_TOFF_MIN	2.0f	/* us between two pulses */
#define STEP_PULSE_LATENCY	0.5f	/* us from the pulse start to the timer */

#define STEPPER_TIMER		TC2
#define PULSE_TIMER		TC4
#define PWM_TIMER		TCC0

/* the step and direction pins are all on PORTB: one write for all axes */
#define STEP_GRP		1
#define STEP_MSK		(PIN_MSK(X_STEP_PIN) | PIN_MSK(Y_STEP_PIN) | PIN_MSK(Z_STEP_PIN))
#define DIR_MSK			(PIN_MSK(X_DIR_PIN) | PIN_MSK(Y_DIR_PIN) | PIN_MSK(Z_DIR_PIN))
#if PIN_GRP(X_STEP_PIN) != STEP_GRP || PIN_GRP(Y_STEP_PIN) != STEP_GRP || \
    PIN_GRP(Z_STEP_PIN) != STEP_GRP || PIN_GRP(X_DIR_PIN) != STEP_GRP || \
    PIN_GRP(Y_DIR_PIN) != STEP_GRP || PIN_GRP(Z_DIR_PIN) != STEP_GRP
#error step and direction pins must all be on PORTB
#endif

static uint32_t step_pins[8], dir_pins[8];	/* per axes_signals_t value */
static uint32_t pulse_ticks, pulse_delay_ticks, min_period;
static axes_signals_t next_step_out;		/* for the delayed pulse */
static volatile bool pulse_delayed;
static spindle_id_t spindle_id = -1;
static bool io_init_done;
static delay_t delay;

/* ----- step and direction outputs ----- */

static void build_pin_tables(void)
{
	int v;

	for (v = 0; v < 8; v++) {
		step_pins[v] = ((v & 1) ? PIN_MSK(X_STEP_PIN) : 0) |
			       ((v & 2) ? PIN_MSK(Y_STEP_PIN) : 0) |
			       ((v & 4) ? PIN_MSK(Z_STEP_PIN) : 0);
		dir_pins[v]  = ((v & 1) ? PIN_MSK(X_DIR_PIN) : 0) |
			       ((v & 2) ? PIN_MSK(Y_DIR_PIN) : 0) |
			       ((v & 4) ? PIN_MSK(Z_DIR_PIN) : 0);
	}
}

static inline void step_out(axes_signals_t s)
{
	uint32_t hi = step_pins[(s.value ^ settings.steppers.step_invert.mask) & 7];

	PORT->Group[STEP_GRP].OUTSET.reg = hi;
	PORT->Group[STEP_GRP].OUTCLR.reg = STEP_MSK & ~hi;
}

static inline void dir_out(axes_signals_t d)
{
	uint32_t hi = dir_pins[(d.value ^ settings.steppers.dir_invert.mask) & 7];

	PORT->Group[STEP_GRP].OUTSET.reg = hi;
	PORT->Group[STEP_GRP].OUTCLR.reg = DIR_MSK & ~hi;
}

/* one enable for all the drivers, follows X */
static void stepper_enable(axes_signals_t enable, bool hold)
{
	enable.mask ^= settings.steppers.enable_invert.mask;
	pin_write(STEPPERS_EN_PIN, enable.x);
}

/* ----- stepper timer ----- */

static inline void tc_sync(Tc *tc, uint32_t bits)
{
	while (tc->COUNT32.SYNCBUSY.reg & bits)
		;
}

/* Issues a command and waits for its execution. CTRLBSET.CMD is a set
 * register: a command written while the previous one is still pending is
 * ORed with it (STOP | RETRIGGER gives UPDATE, which leaves a stopped timer
 * stopped). The core's st_wake_up() calls go_idle() then wake_up() back to
 * back, so each command must be over before the next one is written.
 */
static inline void tc_cmd(Tc *tc, uint8_t cmd)
{
	uint32_t spin = 1000;	/* a few TC clocks are enough; never hang */

	tc_sync(tc, TC_SYNCBUSY_CTRLB);
	tc->COUNT32.CTRLBSET.reg = cmd;
	tc_sync(tc, TC_SYNCBUSY_CTRLB);
	while (tc->COUNT32.CTRLBSET.bit.CMD && --spin)
		;
}

static uint32_t stepper_count(void)
{
	tc_cmd(STEPPER_TIMER, TC_CTRLBSET_CMD_READSYNC);
	tc_sync(STEPPER_TIMER, TC_SYNCBUSY_COUNT);
	return STEPPER_TIMER->COUNT32.COUNT.reg;
}

/* Sets the period of the stepper interrupt. Called from its interrupt, just
 * after the counter wrapped: if the counter already went past the new period
 * (late interrupt, very short period), it is restarted, otherwise it would
 * count up to 2^32.
 *
 * The period is also capped, as in grblHAL's other drivers: at the very end
 * of a deceleration the core may ask for absurd periods (up to 2^32 cycles,
 * minutes per step), which froze the motion for that long.
 */
#define STEPPER_MAX_PERIOD	(1UL << 20)	/* 44 ms at 24 MHz */

static void stepper_cycles_per_tick(uint32_t cycles)
{
	if (cycles < min_period)
		cycles = min_period;
	else if (cycles > STEPPER_MAX_PERIOD)
		cycles = STEPPER_MAX_PERIOD;
	STEPPER_TIMER->COUNT32.CC[0].reg = cycles;
	tc_sync(STEPPER_TIMER, TC_SYNCBUSY_CC0);
	if (stepper_count() >= cycles - 8)
		tc_cmd(STEPPER_TIMER, TC_CTRLBSET_CMD_RETRIGGER);
}

static void stepper_wake_up(void)
{
	hal.stepper.enable((axes_signals_t){ AXES_BITMASK }, false);
	/* ~2 ms for the drivers to wake up before the first step */
	STEPPER_TIMER->COUNT32.CC[0].reg = hal.f_step_timer / 500;
	tc_sync(STEPPER_TIMER, TC_SYNCBUSY_CC0);
	STEPPER_TIMER->COUNT32.INTFLAG.reg = TC_INTFLAG_MASK;
	tc_cmd(STEPPER_TIMER, TC_CTRLBSET_CMD_RETRIGGER);
}

static void stepper_go_idle(bool clear_signals)
{
	tc_cmd(STEPPER_TIMER, TC_CTRLBSET_CMD_STOP);
	if (clear_signals) {
		step_out((axes_signals_t){ 0 });
		dir_out((axes_signals_t){ 0 });
	}
}

/* ----- step pulse timer ----- */

static inline void pulse_timer_start(uint32_t ticks)
{
	static uint32_t cur_ticks;

	if (ticks != cur_ticks) {	/* saves a synchronization */
		cur_ticks = ticks;
		PULSE_TIMER->COUNT16.CC[0].reg = ticks;
	}
	/* same rule as tc_cmd(): the previous retrigger must be over */
	while ((PULSE_TIMER->COUNT16.SYNCBUSY.reg & (TC_SYNCBUSY_CC0 | TC_SYNCBUSY_CTRLB)) ||
	       PULSE_TIMER->COUNT16.CTRLBSET.bit.CMD)
		;
	PULSE_TIMER->COUNT16.CTRLBSET.reg = TC_CTRLBSET_CMD_RETRIGGER;
}

static void stepper_pulse_start(stepper_t *stepper)
{
	if (stepper->dir_changed.bits) {
		stepper->dir_changed.bits = 0;
		dir_out(stepper->dir_out);
	}
	if (stepper->step_out.bits) {
		step_out(stepper->step_out);
		pulse_timer_start(pulse_ticks);
	}
}

/* same, with a delay between a direction change and the step pulse */
static void stepper_pulse_start_delayed(stepper_t *stepper)
{
	if (stepper->dir_changed.bits) {
		stepper->dir_changed.bits = 0;
		dir_out(stepper->dir_out);
		if (stepper->step_out.bits) {
			next_step_out = stepper->step_out;
			pulse_delayed = true;
			pulse_timer_start(pulse_delay_ticks);
		}
		return;
	}
	if (stepper->step_out.bits) {
		step_out(stepper->step_out);
		pulse_timer_start(pulse_ticks);
	}
}

void TC4_Handler(void)
{
	PULSE_TIMER->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
	if (pulse_delayed) {
		pulse_delayed = false;
		step_out(next_step_out);
		pulse_timer_start(pulse_ticks);
	} else
		step_out((axes_signals_t){ 0 });
}

void TC2_Handler(void)
{
	STEPPER_TIMER->COUNT32.INTFLAG.reg = TC_INTFLAG_OVF;
	hal.stepper.interrupt_callback();
}

/* ----- limits and probe ----- */

/* the inputs on the EIC: the limits, then the control inputs */
static const struct {
	uint8_t pin, eic;
} eic_in[] = {
	{ X_LIMIT_PIN, X_LIMIT_EIC },
	{ Y_LIMIT_PIN, Y_LIMIT_EIC },
	{ Z_LIMIT_PIN, Z_LIMIT_EIC },
	{ RESET_PIN, RESET_EIC },
	{ FEED_HOLD_PIN, FEED_HOLD_EIC },
	{ CYCLE_START_PIN, CYCLE_START_EIC },
};

#define LIMIT_EIC_MSK	((1 << X_LIMIT_EIC) | (1 << Y_LIMIT_EIC) | (1 << Z_LIMIT_EIC))
#define CONTROL_EIC_MSK	((1 << RESET_EIC) | (1 << FEED_HOLD_EIC) | (1 << CYCLE_START_EIC))

static limit_signals_t limits_get_state(void)
{
	limit_signals_t s = { 0 };

	s.min.x = pin_read(X_LIMIT_PIN);
	s.min.y = pin_read(Y_LIMIT_PIN);
	s.min.z = pin_read(Z_LIMIT_PIN);
	/* grblHAL's convention: high is triggered (normally closed switches
	 * to GND with the pull-ups), $5 inverts it for normally open ones
	 */
	s.min.value ^= settings.limits.invert.mask;
	return s;
}

/* the limit interrupts, off during homing */
static void limits_enable(bool on, axes_signals_t homing_cycle)
{
	if (on && !homing_cycle.mask) {
		EIC->INTFLAG.reg = LIMIT_EIC_MSK;
		EIC->INTENSET.reg = LIMIT_EIC_MSK;
	} else
		EIC->INTENCLR.reg = LIMIT_EIC_MSK;
}

/* the control inputs: high is active, $14 inverts it (the default, 7, is
 * for normally open buttons to GND, so that unconnected inputs are idle)
 */
static control_signals_t control_get_state(void)
{
	control_signals_t s = { 0 };

	s.reset = pin_read(RESET_PIN);
	s.feed_hold = pin_read(FEED_HOLD_PIN);
	s.cycle_start = pin_read(CYCLE_START_PIN);
	s.value ^= settings.control_invert.mask & hal.signals_cap.mask;
	return s;
}

static void limit_irq(int line)
{
	EIC->INTFLAG.reg = 1 << line;
	hal.limits.interrupt_callback(limits_get_state());
}

static void control_irq(int line)
{
	EIC->INTFLAG.reg = 1 << line;
	hal.control.interrupt_callback(control_get_state());
}

void EIC_0_Handler(void) { limit_irq(0); }
void EIC_1_Handler(void) { limit_irq(1); }
void EIC_6_Handler(void) { limit_irq(6); }
void EIC_2_Handler(void) { control_irq(2); }
void EIC_4_Handler(void) { control_irq(4); }
void EIC_5_Handler(void) { control_irq(5); }

static void eic_init(void)
{
	unsigned i;

	MCLK->APBAMASK.reg |= MCLK_APBAMASK_EIC;
	EIC->CTRLA.reg = EIC_CTRLA_SWRST;
	while (EIC->SYNCBUSY.reg)
		;
	/* the 32 kHz clock: its majority filter takes switch noise away */
	EIC->CTRLA.reg = EIC_CTRLA_CKSEL;
	for (i = 0; i < sizeof(eic_in) / sizeof(eic_in[0]); i++) {
		int l = eic_in[i].eic;

		EIC->CONFIG[l / 8].reg |= (EIC_CONFIG_SENSE0_BOTH_Val | 8) << (4 * (l % 8));
		pin_input(eic_in[i].pin, 1);
		pin_func(eic_in[i].pin, 0);	/* function A: EIC */
		NVIC_SetPriority(EIC_0_IRQn + l, 2);
		NVIC_EnableIRQ(EIC_0_IRQn + l);
	}
	EIC->CTRLA.reg = EIC_CTRLA_CKSEL | EIC_CTRLA_ENABLE;
	while (EIC->SYNCBUSY.reg)
		;
	/* the control inputs are always on, the limits follow $21 */
	EIC->INTFLAG.reg = CONTROL_EIC_MSK;
	EIC->INTENSET.reg = CONTROL_EIC_MSK;
}

/* the raw level, polled by the core which applies $6 */
static bool probe_get_input(void *input)
{
	return pin_read(PROBE_PIN);
}

/* ----- laser (PWM spindle) ----- */

/* the value asked by the core, and the cap applied in "show path" mode */
static volatile uint32_t pwm_req, pwm_dot = 1;
static volatile bool dot_only;

/* called from the stepper interrupt in laser mode, and from the foreground */
static inline void pwm_write(uint32_t v)
{
	pwm_req = v;
	PWM_TIMER->CCBUF[LASER_PWM_CC].reg = (dot_only && v > pwm_dot) ? pwm_dot : v;
}

void laser_dot_only(bool on)
{
	uint32_t prim = __get_PRIMASK();

	__disable_irq();
	dot_only = on;
	pwm_write(pwm_req);
	__set_PRIMASK(prim);
}

bool laser_dot_is_on(void)
{
	return dot_only;
}

static void pwm_off(spindle_ptrs_t *spindle)
{
	pwm_write(spindle->context.pwm->flags.always_on ? spindle->context.pwm->off_value : 0);
}

/* there is no enable pin: "on" only matters to the PWM's off value */
static void spindle_off(spindle_ptrs_t *spindle)
{
	spindle->context.pwm->flags.enable_out = Off;
}

static void spindle_on(spindle_ptrs_t *spindle)
{
	spindle->context.pwm->flags.enable_out = On;
}

static void spindle_set_speed(spindle_ptrs_t *spindle, uint_fast16_t pwm_value)
{
	if (pwm_value == spindle->context.pwm->off_value) {
		if (spindle->context.pwm->flags.rpm_controlled) {
			spindle_off(spindle);
			if (spindle->context.pwm->flags.laser_off_overdrive)
				pwm_write(spindle->context.pwm->pwm_overdrive);
			else
				pwm_off(spindle);
		} else
			pwm_off(spindle);
	} else {
		if (!spindle->context.pwm->flags.enable_out && spindle->context.pwm->flags.rpm_controlled)
			spindle_on(spindle);
		pwm_write(pwm_value);
	}
}

static uint_fast16_t spindle_get_pwm(spindle_ptrs_t *spindle, float rpm)
{
	return spindle->context.pwm->compute_value(spindle->context.pwm, rpm, false);
}

static void laser_set_state_variable(spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
	if (!state.on || (rpm == 0.0f && spindle->context.pwm->flags.rpm_controlled)) {
		spindle_off(spindle);
		pwm_off(spindle);
	} else {
		spindle_on(spindle);
		spindle_set_speed(spindle, spindle->context.pwm->compute_value(spindle->context.pwm, rpm, false));
	}
}

/* without valid PWM settings: on is full power */
static void laser_set_state(spindle_ptrs_t *spindle, spindle_state_t state, float rpm)
{
	pwm_write(state.on ? PWM_TIMER->PER.reg + 1 : 0);
}

static spindle_state_t spindle_get_state(spindle_ptrs_t *spindle)
{
	spindle_state_t state = { 0 };

	state.on = spindle->param->state.on;
	return state;
}

/* The inversion ($16) is done by the hardware alone: the core is given a
 * copy of the settings without it, otherwise it would also invert the
 * values it precomputes (the off value) and they would be inverted twice.
 */
static bool spindle_config(spindle_ptrs_t *spindle)
{
	static spindle_pwm_t spindle_pwm = { .offset = -1 };
	static spindle_pwm_settings_t pwm_settings;
	static const uint16_t prescalers[] = { 1, 2, 4, 8, 16, 64, 256, 1024 };
	bool invert;
	unsigned psc = 0;

	if (spindle == NULL)
		return false;

	pwm_settings = settings.pwm_spindle;
	invert = pwm_settings.invert.pwm;
	pwm_settings.invert.pwm = Off;

	if (spindle_precompute_pwm_values(spindle, &spindle_pwm, &pwm_settings, GCLK_TIMERS_HZ)) {
		while (spindle_pwm.period > 0xffffff && psc < 7) {
			psc++;
			spindle_precompute_pwm_values(spindle, &spindle_pwm, &pwm_settings,
						      GCLK_TIMERS_HZ / prescalers[psc]);
		}
		spindle->set_state = laser_set_state_variable;

		/* Discard any buffered compare value left by the spindle-off hook.
		 * A stopped counter cannot latch it at the next PWM boundary.
		 */
		PWM_TIMER->CTRLA.bit.ENABLE = 0;
		while (PWM_TIMER->SYNCBUSY.bit.ENABLE)
			;
		PWM_TIMER->CTRLA.reg = TCC_CTRLA_SWRST;
		while (PWM_TIMER->SYNCBUSY.bit.SWRST)
			;
		PWM_TIMER->CTRLA.reg = TCC_CTRLA_PRESCALER(psc) | TCC_CTRLA_PRESCSYNC_PRESC;
		PWM_TIMER->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
		PWM_TIMER->DRVCTRL.reg = invert ? (TCC_DRVCTRL_INVEN0 << LASER_PWM_CC) : 0;
		PWM_TIMER->PER.reg = spindle_pwm.period - 1;
		/* start at the off value: $34 > 0 keeps a dim dot */
		pwm_req = spindle_pwm.flags.always_on ? spindle_pwm.off_value : 0;
		PWM_TIMER->CC[LASER_PWM_CC].reg = pwm_req;
		/* the "show path" level: the off value, else 0.1 % */
		pwm_dot = spindle_pwm.flags.always_on ? spindle_pwm.off_value : spindle_pwm.period / 1000;
		if (!pwm_dot)
			pwm_dot = 1;
		while (PWM_TIMER->SYNCBUSY.reg)
			;
		PWM_TIMER->CTRLA.bit.ENABLE = 1;
		while (PWM_TIMER->SYNCBUSY.bit.ENABLE)
			;
	} else {
		if (spindle->context.pwm->flags.enable_out)
			spindle->set_state(spindle, (spindle_state_t){ 0 }, 0.0f);
		spindle->set_state = laser_set_state;
	}
	spindle_update_caps(spindle, spindle->cap.variable ? &spindle_pwm : NULL);
	return true;
}

/* ----- the driver's own settings ($450) ----- */

#define SETTING_PWM_STRONG	Setting_UserDefined_0	/* $450 */

static struct {
	uint8_t pwm_strong;		/* laser PWM pin with the strong drive */
} wio_settings;

static nvs_address_t nvs_address;

static status_code_t set_pwm_strong(setting_id_t id, uint_fast16_t value)
{
	wio_settings.pwm_strong = value != 0;
	pin_drive(LASER_PWM_PIN, wio_settings.pwm_strong);
	return Status_OK;
}

static uint32_t get_pwm_strong(setting_id_t id)
{
	return wio_settings.pwm_strong;
}

static const setting_detail_t wio_setting_list[] = {
	{ SETTING_PWM_STRONG, Group_Spindle, "Laser PWM strong drive", NULL, Format_Bool, NULL,
	  NULL, NULL, Setting_NonCoreFn, set_pwm_strong, get_pwm_strong, NULL, { 0 } },
};

static const setting_descr_t wio_setting_descr[] = {
	{ SETTING_PWM_STRONG, "Strong output drive on the laser PWM pin (header pin 29): "
	  "several times the current, for an optocoupler input or a long cable, "
	  "and faster edges. 0 = the normal drive of the other outputs." },
};

static void wio_settings_save(void)
{
	hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&wio_settings, sizeof(wio_settings), true);
}

static void wio_settings_restore(void)
{
	wio_settings.pwm_strong = 1;
	wio_settings_save();
}

static void wio_settings_load(void)
{
	if (hal.nvs.memcpy_from_nvs((uint8_t *)&wio_settings, nvs_address, sizeof(wio_settings),
				    true) != NVS_TransferResult_OK)
		wio_settings_restore();
}

static void wio_settings_register(void)
{
	static setting_details_t details = {
		.settings = wio_setting_list,
		.n_settings = sizeof(wio_setting_list) / sizeof(wio_setting_list[0]),
		.descriptions = wio_setting_descr,
		.n_descriptions = sizeof(wio_setting_descr) / sizeof(wio_setting_descr[0]),
		.save = wio_settings_save,
		.load = wio_settings_load,
		.restore = wio_settings_restore,
	};

	wio_settings.pwm_strong = 1;	/* used if the NVS has no room */
	if ((nvs_address = nvs_alloc(sizeof(wio_settings))))
		settings_register(&details);
}

static void pwm_init(void)
{
	GCLK->PCHCTRL[TCC0_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TCC0;
	PWM_TIMER->CTRLA.reg = TCC_CTRLA_SWRST;
	while (PWM_TIMER->SYNCBUSY.bit.SWRST)
		;
	pin_output(LASER_PWM_PIN, 0);
	pin_func(LASER_PWM_PIN, LASER_PWM_FUNC);
	/* the laser's cable can be ~1 m and its input an optocoupler's LED */
	pin_drive(LASER_PWM_PIN, wio_settings.pwm_strong);
}

/* ----- air assist ----- */

static void air_set_state(coolant_state_t mode)
{
	mode.value ^= settings.coolant.invert.mask;
	pin_write(COOLANT_FLOOD_PIN, mode.flood);
}

static coolant_state_t air_get_state(void)
{
	coolant_state_t state = { 0 };

	state.flood = (PORT->Group[PIN_GRP(COOLANT_FLOOD_PIN)].OUT.reg & PIN_MSK(COOLANT_FLOOD_PIN)) != 0;
	state.value ^= settings.coolant.invert.mask;
	return state;
}

/* ----- misc HAL services ----- */

static void delay_tick(void)
{
	if (delay.ms && !--delay.ms && delay.callback) {
		delay_callback_ptr cb = delay.callback;

		delay.callback = NULL;
		cb();
	}
}

static void driver_delay(uint32_t ms, delay_callback_ptr callback)
{
	if ((delay.ms = ms) > 0) {
		if (!(delay.callback = callback)) {
			while (delay.ms)
				task_execute(true);
		}
	} else if (callback)
		callback();
}

static volatile uint32_t irq_lock;

static void irq_disable(void)
{
	if (!__get_PRIMASK() || irq_lock) {
		irq_lock++;
		__disable_irq();
	}
}

static void irq_enable(void)
{
	if (irq_lock && !--irq_lock)
		__enable_irq();
}

static void bits_set_atomic(volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
	uint32_t prim = __get_PRIMASK();

	__disable_irq();
	*ptr |= bits;
	__set_PRIMASK(prim);
}

static uint_fast16_t bits_clear_atomic(volatile uint_fast16_t *ptr, uint_fast16_t bits)
{
	uint32_t prim = __get_PRIMASK();
	uint_fast16_t prev;

	__disable_irq();
	prev = *ptr;
	*ptr &= ~bits;
	__set_PRIMASK(prim);
	return prev;
}

static uint_fast16_t value_set_atomic(volatile uint_fast16_t *ptr, uint_fast16_t value)
{
	uint32_t prim = __get_PRIMASK();
	uint_fast16_t prev;

	__disable_irq();
	prev = *ptr;
	*ptr = value;
	__set_PRIMASK(prim);
	return prev;
}

static uint32_t get_elapsed_ticks(void)
{
	return millis();
}

static void driver_reboot(void)
{
	NVIC_SystemReset();
}

/* ----- settings and setup ----- */

static void settings_changed(settings_t *s, settings_changed_flags_t changed)
{
	float us;

	if (!io_init_done)
		return;

	hal.stepper.go_idle(true);

	if (changed.spindle) {
		spindle_ptrs_t *spindle = spindle_get_hal(spindle_id, SpindleHAL_Configured);

		if (changed.mode_only && !changed.restore_defaults && spindle)
			spindle_update_caps(spindle, spindle->cap.variable ? spindle->context.pwm : NULL);
		else {
			spindle_config(spindle);
			if (spindle_id == spindle_get_default())
				spindle_select(spindle_id);
		}
	}

	us = s->steppers.pulse_microseconds - STEP_PULSE_LATENCY;
	pulse_ticks = (uint32_t)ceilf((us > 0.5f ? us : 0.5f) * PULSE_TICKS_US);
	min_period = (uint32_t)ceilf((s->steppers.pulse_microseconds + STEP_PULSE_TOFF_MIN) *
				     (STEPPER_TIMER_HZ / 1000000.0f));

	if (hal.driver_cap.step_pulse_delay && s->steppers.pulse_delay_microseconds > 0.0f) {
		pulse_delay_ticks = (uint32_t)ceilf(s->steppers.pulse_delay_microseconds * PULSE_TICKS_US);
		hal.stepper.pulse_start = stepper_pulse_start_delayed;
	} else
		hal.stepper.pulse_start = stepper_pulse_start;

	hal.limits.enable(s->limits.flags.hard_enabled, (axes_signals_t){ 0 });
}

static void timers_init(void)
{
	/* stepper timer: TC2+TC3 in 32-bit mode, 24 MHz, free running in MFRQ */
	GCLK->PCHCTRL[TC2_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
	MCLK->APBBMASK.reg |= MCLK_APBBMASK_TC2 | MCLK_APBBMASK_TC3;
	STEPPER_TIMER->COUNT32.CTRLA.reg = TC_CTRLA_SWRST;
	tc_sync(STEPPER_TIMER, TC_SYNCBUSY_SWRST);
	STEPPER_TIMER->COUNT32.CTRLA.reg = TC_CTRLA_MODE_COUNT32 | TC_CTRLA_PRESCALER_DIV2 |
		TC_CTRLA_PRESCSYNC_PRESC;
	STEPPER_TIMER->COUNT32.WAVE.reg = TC_WAVE_WAVEGEN_MFRQ;
	STEPPER_TIMER->COUNT32.CC[0].reg = 0xffffffff;
	STEPPER_TIMER->COUNT32.INTENSET.reg = TC_INTENSET_OVF;
	STEPPER_TIMER->COUNT32.CTRLA.reg |= TC_CTRLA_ENABLE;
	tc_sync(STEPPER_TIMER, TC_SYNCBUSY_ENABLE | TC_SYNCBUSY_CC0);
	tc_cmd(STEPPER_TIMER, TC_CTRLBSET_CMD_STOP);
	NVIC_SetPriority(TC2_IRQn, 1);
	NVIC_EnableIRQ(TC2_IRQn);

	/* step pulse timer: TC4, 16-bit one-shot at 48 MHz */
	GCLK->PCHCTRL[TC4_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
	MCLK->APBCMASK.reg |= MCLK_APBCMASK_TC4;
	PULSE_TIMER->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
	while (PULSE_TIMER->COUNT16.SYNCBUSY.bit.SWRST)
		;
	PULSE_TIMER->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV1;
	PULSE_TIMER->COUNT16.WAVE.reg = TC_WAVE_WAVEGEN_MFRQ;
	PULSE_TIMER->COUNT16.CTRLBSET.reg = TC_CTRLBSET_ONESHOT;
	while (PULSE_TIMER->COUNT16.SYNCBUSY.bit.CTRLB)
		;
	PULSE_TIMER->COUNT16.CC[0].reg = 100;
	PULSE_TIMER->COUNT16.INTENSET.reg = TC_INTENSET_OVF;
	PULSE_TIMER->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
	while (PULSE_TIMER->COUNT16.SYNCBUSY.reg)
		;
	/* enabling a one-shot timer starts it: let it run out */
	while (!(PULSE_TIMER->COUNT16.INTFLAG.reg & TC_INTFLAG_OVF))
		;
	PULSE_TIMER->COUNT16.INTFLAG.reg = TC_INTFLAG_MASK;
	NVIC_SetPriority(TC4_IRQn, 0);
	NVIC_EnableIRQ(TC4_IRQn);
}

static bool driver_setup(settings_t *s)
{
	pin_output(X_STEP_PIN, 0);
	pin_output(Y_STEP_PIN, 0);
	pin_output(Z_STEP_PIN, 0);
	pin_output(X_DIR_PIN, 0);
	pin_output(Y_DIR_PIN, 0);
	pin_output(Z_DIR_PIN, 0);
	pin_output(STEPPERS_EN_PIN, 0);
	pin_output(COOLANT_FLOOD_PIN, 0);
	pin_input(PROBE_PIN, 1);
	stepper_enable(st_get_enable_out(), false);
	air_set_state((coolant_state_t){ 0 });

	timers_init();
	pwm_init();
	eic_init();

	io_init_done = s->version.id == 23;
	/* the core configures and selects the spindle afterwards */
	settings_changed(s, (settings_changed_flags_t){ 0 });
	return io_init_done;
}

#if WIO_QUEUE_STOP_DIAGNOSTICS
static on_realtime_report_ptr previous_realtime_report;

static void report_queue_stops(stream_write_ptr write, report_tracking_flags_t flags)
{
	if (previous_realtime_report)
		previous_realtime_report(write, flags);
	if (state_get() != STATE_IDLE)
		return;
	write("|QStop:");
	write(uitoa(wio_queue_stops));
	write(",");
	write(uitoa(wio_moving_queue_stops));
	write(",");
	write(uitoa(wio_pending_queue_stops));
}
#endif

bool driver_init(void)
{
	static const spindle_ptrs_t spindle = {
		.type = SpindleType_PWM,
		.ref_id = SPINDLE_PWM0_NODIR,
		.config = spindle_config,
		.set_state = laser_set_state_variable,
		.get_state = spindle_get_state,
		.get_pwm = spindle_get_pwm,
		.update_pwm = spindle_set_speed,
		.cap = {
			.gpio_controlled = On,
			.variable = On,
			.laser = On,
			.pwm_invert = On,
		},
	};

	build_pin_tables();
	systick_hook = delay_tick;

	hal.info = "SAMD51P19A";
	hal.board = "Wio Terminal";
	hal.driver_version = "261129";
	hal.driver_url = "https://github.com/grblHAL";
	hal.driver_setup = driver_setup;
	hal.f_mcu = F_CPU / 1000000UL;
	hal.f_step_timer = STEPPER_TIMER_HZ;
	hal.step_us_min = 2.0f;
	hal.rx_buffer_size = RX_BUFFER_SIZE;
	hal.delay_ms = driver_delay;
	hal.reboot = driver_reboot;
	grbl.on_settings_changed = settings_changed;
#if WIO_QUEUE_STOP_DIAGNOSTICS
	previous_realtime_report = grbl.on_realtime_report;
	grbl.on_realtime_report = report_queue_stops;
#endif

	hal.stepper.wake_up = stepper_wake_up;
	hal.stepper.go_idle = stepper_go_idle;
	hal.stepper.enable = stepper_enable;
	hal.stepper.cycles_per_tick = stepper_cycles_per_tick;
	hal.stepper.pulse_start = stepper_pulse_start;

	hal.limits.enable = limits_enable;
	hal.limits.get_state = limits_get_state;
	hal.coolant.set_state = air_set_state;
	hal.coolant.get_state = air_get_state;
	hal.control.get_state = control_get_state;

	hal.irq_enable = irq_enable;
	hal.irq_disable = irq_disable;
	hal.set_bits_atomic = bits_set_atomic;
	hal.clear_bits_atomic = bits_clear_atomic;
	hal.set_value_atomic = value_set_atomic;
	hal.get_elapsed_ticks = get_elapsed_ticks;
	hal.get_micros = micros64;

	hal.nvs.type = NVS_Flash;
	hal.nvs.memcpy_from_flash = memcpy_from_flash;
	hal.nvs.memcpy_to_flash = memcpy_to_flash;
	wio_settings_register();	/* after hal.nvs, before the core loads */

	hal.limits_cap.min.x = hal.limits_cap.min.y = hal.limits_cap.min.z = On;
	hal.signals_cap.reset = hal.signals_cap.feed_hold = hal.signals_cap.cycle_start = On;
	hal.coolant_cap.flood = On;
	hal.driver_cap.step_pulse_delay = On;
	hal.driver_cap.limits_pull_up = On;
	hal.driver_cap.probe_pull_up = On;

	spindle_id = spindle_register(&spindle, "Laser");
	probe_add(Probe_Default, 0xff, IRQ_Mode_None, NULL, probe_get_input);

	stream_connect(usb_serial_init());
	ui_init();

	return hal.version == 10;
}
