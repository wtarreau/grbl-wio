/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * grbl-wio - grblHAL's stream over the TinyUSB CDC port.
 *
 * Its structure follows the USB streams of grblHAL's RP2040 and STM32
 * drivers: Copyright (c) 2019-2026 Terje Io, GPLv3 or later. This file is
 * therefore under the same license.
 *
 * TinyUSB runs without an OS: tud_task() moves the received packets into the
 * CDC FIFO and starts the transmissions. Everything here runs in the
 * foreground, from grblHAL's realtime hook (called very often, including
 * while the core waits for room in the planner) and from the write calls
 * while they wait for room in the USB FIFO. This keeps TinyUSB in a single
 * context: no locking is needed.
 *
 * Received bytes go through the realtime command filter (?, !, ~, ctrl-X,
 * overrides...) as they are taken from the FIFO, then into grblHAL's input
 * buffer.
 */
#include <string.h>
#include "board.h"
#include "tusb.h"
#include "usb.h"
#include "usb_serial.h"
#include "grbl/hal.h"
#include "grbl/protocol.h"

static stream_rx_buffer_t rxbuf;
static enqueue_realtime_command_ptr enqueue_realtime_command = protocol_enqueue_realtime_command;
static on_execute_realtime_ptr on_execute_realtime;
static volatile bool polling;

/* runs TinyUSB and moves what it received into rxbuf */
static void usb_poll(void)
{
	uint8_t tmp[64];
	uint32_t n, i;

	if (polling)
		return;
	polling = true;
	tud_task();

	while (tud_cdc_available()) {
		/* realtime commands are taken even when rxbuf is full */
		n = tud_cdc_read(tmp, sizeof(tmp));
		for (i = 0; i < n; i++) {
			uint8_t c = tmp[i];

			if (enqueue_realtime_command(c))
				continue;
			uint_fast16_t next = BUFNEXT(rxbuf.head, rxbuf);
			if (next == rxbuf.tail)
				rxbuf.overflow = On;
			else {
				rxbuf.data[rxbuf.head] = c;
				rxbuf.head = next;
			}
		}
		/* stop pulling while the core has no room: the host waits */
		if (BUFCOUNT(rxbuf.head, rxbuf.tail, RX_BUFFER_SIZE) > RX_BUFFER_SIZE - 128)
			break;
	}
	polling = false;
}

static void execute_realtime(uint_fast16_t state)
{
	on_execute_realtime(state);
	usb_poll();
}

static bool is_connected(void)
{
	return tud_cdc_connected();
}

static uint16_t rx_free(void)
{
	uint_fast16_t tail = rxbuf.tail, head = rxbuf.head;

	return (uint16_t)((RX_BUFFER_SIZE - 1) - BUFCOUNT(head, tail, RX_BUFFER_SIZE));
}

static uint16_t rx_count(void)
{
	uint_fast16_t tail = rxbuf.tail, head = rxbuf.head;

	return (uint16_t)BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static void rx_flush(void)
{
	rxbuf.tail = rxbuf.head;
}

static void rx_cancel(void)
{
	rxbuf.data[rxbuf.head] = ASCII_CAN;
	rxbuf.tail = rxbuf.head;
	rxbuf.head = BUFNEXT(rxbuf.head, rxbuf);
}

static int32_t get_c(void)
{
	uint_fast16_t tail = rxbuf.tail;
	int32_t c;

	if (tail == rxbuf.head)
		return -1;
	c = rxbuf.data[tail];
	rxbuf.tail = BUFNEXT(tail, rxbuf);
	return c;
}

/* queues <len> bytes, waiting for room; gives up when the host is gone */
static void write_n(const uint8_t *s, uint16_t len)
{
	while (len) {
		uint32_t n;

		if (!tud_cdc_connected())
			return;
		n = tud_cdc_write(s, len);
		s += n, len -= n;
		if (len) {
			tud_cdc_write_flush();
			usb_poll();
			if (!hal.stream_blocking_callback())
				return;
		}
	}
	tud_cdc_write_flush();
}

static void write_s(const char *s)
{
	write_n((const uint8_t *)s, strlen(s));
}

static bool put_c(const uint8_t c)
{
	write_n(&c, 1);
	return true;
}

static bool suspend_input(bool suspend)
{
	return stream_rx_suspend(&rxbuf, suspend);
}

static bool enqueue_rt_command(uint8_t c)
{
	return enqueue_realtime_command(c);
}

static enqueue_realtime_command_ptr set_rt_handler(enqueue_realtime_command_ptr handler)
{
	enqueue_realtime_command_ptr prev = enqueue_realtime_command;

	if (handler)
		enqueue_realtime_command = handler;
	return prev;
}

void usb_line_state(bool dtr, bool rts)
{
	stream_usb_linestate_changed(0, (serial_linestate_t){ .dtr = dtr, .rts = rts });
}

const io_stream_t *usb_serial_init(void)
{
	static const io_stream_t stream = {
		.type = StreamType_Serial,
		.state.is_usb = On,
		.state.linestate_event = On,
		.is_connected = is_connected,
		.read = get_c,
		.write = write_s,
		.write_n = write_n,
		.write_char = put_c,
		.enqueue_rt_command = enqueue_rt_command,
		.get_rx_buffer_free = rx_free,
		.get_rx_buffer_count = rx_count,
		.reset_read_buffer = rx_flush,
		.cancel_read_buffer = rx_cancel,
		.suspend_read = suspend_input,
		.set_enqueue_rt_handler = set_rt_handler,
	};

	usb_init();
	on_execute_realtime = grbl.on_execute_realtime;
	grbl.on_execute_realtime = execute_realtime;
	return &stream;
}
