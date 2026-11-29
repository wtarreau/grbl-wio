/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - bring-up test of the board: clocks, LED, LCD, keys and the USB
 * serial port. It echoes what it receives and knows a few commands:
 *
 *   ?   help
 *   T   sends 1 MiB and tells the rate      (host: cat /dev/ttyACM0 > /dev/null)
 *   R   receives 1 MiB and tells the rate   (host: head -c 1M /dev/zero > /dev/ttyACM0)
 *   B   reboots into the UF2 bootloader
 *
 * The LCD shows the uptime, the USB state, the keys pressed and the last
 * test's result.
 */
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "keys.h"
#include "lcd.h"
#include "tusb.h"
#include "usb.h"

#define TEST_SIZE	(1024 * 1024)

static char result[40] = "no test yet";

static void cdc_puts(const char *s)
{
	int len = strlen(s);

	while (len > 0 && tud_cdc_connected()) {
		int n = tud_cdc_write(s, len);

		s += n, len -= n;
		if (len)
			tud_task();
	}
	tud_cdc_write_flush();
}

static void help(void)
{
	cdc_puts("\r\ngrbl-wio bring-up. T: send 1 MiB, R: receive 1 MiB, "
		 "B: bootloader, other: echo\r\n");
}

static void report(const char *what, uint32_t bytes, uint32_t ms)
{
	char buf[80];

	if (!ms)
		ms = 1;
	snprintf(result, sizeof(result), "%s %lu kB/s", what,
		 (unsigned long)(bytes / ms * 1000 / 1024));
	snprintf(buf, sizeof(buf), "\r\n%s: %lu bytes in %lu ms = %s\r\n", what,
		 (unsigned long)bytes, (unsigned long)ms, result);
	cdc_puts(buf);
}

static void tx_test(void)
{
	static char block[512];
	uint32_t sent = 0, start;
	int i;

	for (i = 0; i < (int)sizeof(block); i++)
		block[i] = (i % 64 == 63) ? '\n' : 'A' + i % 26;
	start = millis();
	while (sent < TEST_SIZE && tud_cdc_connected()) {
		uint32_t avail = tud_cdc_write_available();

		if (avail > sizeof(block))
			avail = sizeof(block);
		if (avail > TEST_SIZE - sent)
			avail = TEST_SIZE - sent;
		sent += tud_cdc_write(block, avail);
		tud_task();
	}
	tud_cdc_write_flush();
	report("TX", sent, millis() - start);
}

static void rx_test(void)
{
	static char buf[512];
	uint32_t got = 0, start = 0, last = millis();

	cdc_puts("\r\nwaiting for 1 MiB...\r\n");
	while (got < TEST_SIZE && tud_cdc_connected()) {
		uint32_t n;

		tud_task();
		n = tud_cdc_read(buf, sizeof(buf));
		if (n) {
			if (!got)
				start = millis();
			got += n;
			last = millis();
		} else if (millis() - last > 5000)
			break;	/* the sender stopped */
	}
	report("RX", got, last - start);
}

static void draw_static(void)
{
	lcd_fill(0, 0, LCD_W, 28, C_BLUE);
	lcd_text(8, 6, "grbl-wio bring-up", 1, C_WHITE, C_BLUE);
	lcd_text(8, 40, "uptime", 1, C_GREY, C_BLACK);
	lcd_text(8, 64, "USB", 1, C_GREY, C_BLACK);
	lcd_text(8, 88, "keys", 1, C_GREY, C_BLACK);
	lcd_text(8, 112, "test", 1, C_GREY, C_BLACK);
	lcd_text(8, 216, "T/R/B over USB serial, ? for help", 1, C_GREY, C_BLACK);
}

static void draw_status(uint32_t keys)
{
	static const char *const names[] = { "A", "B", "C", "U", "D", "L", "R", "P" };
	char buf[40];
	int i, x = 72;

	snprintf(buf, sizeof(buf), "%lu.%lu s   ", (unsigned long)(millis() / 1000),
		 (unsigned long)(millis() / 100 % 10));
	lcd_text(72, 40, buf, 1, C_WHITE, C_BLACK);
	lcd_text(72, 64, tud_cdc_connected() ? "port open  " :
		 tud_mounted() ? "mounted    " : "not mounted",
		 1, tud_mounted() ? C_GREEN : C_ORANGE, C_BLACK);
	for (i = 0; i < 8; i++)
		x = lcd_text(x, 88, names[i], 1, (keys & (1 << i)) ? C_BLACK : C_GREY,
			     (keys & (1 << i)) ? C_YELLOW : C_BLACK) + 8;
	snprintf(buf, sizeof(buf), "%-28s", result);
	lcd_text(72, 112, buf, 1, C_CYAN, C_BLACK);
}

int main(void)
{
	uint32_t last_draw = 0, last_blink = 0, keys, last_keys = ~0;
	int was_connected = 0;

	clock_init();
	pin_output(PIN_LED, 0);
	keys_init();
	lcd_init();
	usb_init();
	draw_static();

	while (1) {
		tud_task();

		if (tud_cdc_connected() != was_connected) {
			was_connected = tud_cdc_connected();
			if (was_connected)
				help();
		}

		while (tud_cdc_available()) {
			char c = tud_cdc_read_char();

			if (c == 'T')
				tx_test();
			else if (c == 'R')
				rx_test();
			else if (c == 'B')
				reboot_to_bootloader();
			else if (c == '?')
				help();
			else {
				tud_cdc_write_char(c);
				tud_cdc_write_flush();
			}
		}

		if (millis() - last_blink >= 500) {
			last_blink = millis();
			pin_toggle(PIN_LED);
		}

		keys = keys_raw();
		if (keys != last_keys || millis() - last_draw >= 100) {
			last_keys = keys;
			last_draw = millis();
			draw_status(keys);
		}
	}
}
