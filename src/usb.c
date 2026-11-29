/* SPDX-License-Identifier: MIT */
/*
 * grbl-wio - the USB device: one CDC ACM serial port through TinyUSB.
 *
 * It uses Seeed's VID:PID of the Wio Terminal's Arduino sketches so that
 * the host's rules and tools (bossac) treat it the same way, including the
 * "1200 bps touch": opening the port at 1200 bps then closing it reboots
 * into the UF2 bootloader.
 */
#include <string.h>
#include "board.h"
#include "tusb.h"
#include "usb.h"

#define USB_VID		0x2886
#define USB_PID		0x802D
#define USB_BCD		0x0100

/* the IRQs of the USB peripheral, all handled the same way */
void USB_0_Handler(void) { tud_int_handler(0); }
void USB_1_Handler(void) { tud_int_handler(0); }
void USB_2_Handler(void) { tud_int_handler(0); }
void USB_3_Handler(void) { tud_int_handler(0); }

void usb_init(void)
{
	/* 48 MHz from GCLK1, the bus clocks */
	GCLK->PCHCTRL[USB_GCLK_ID].reg = GCLK_PCHCTRL_GEN_GCLK1 | GCLK_PCHCTRL_CHEN;
	MCLK->AHBMASK.reg |= MCLK_AHBMASK_USB;
	MCLK->APBBMASK.reg |= MCLK_APBBMASK_USB;

	/* D- and D+ to the USB (function H) */
	pin_output(PIN_USB_DM, 0);
	pin_output(PIN_USB_DP, 0);
	pin_func(PIN_USB_DM, 7);
	pin_func(PIN_USB_DP, 7);

	tusb_rhport_init_t dev_init = {
		.role = TUSB_ROLE_DEVICE,
		.speed = TUSB_SPEED_AUTO,
	};
	tusb_init(0, &dev_init);
}

/* the application's view of DTR/RTS changes, if it wants one */
__attribute__((weak)) void usb_line_state(bool dtr, bool rts)
{
}

/* the 1200 bps touch */
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
	cdc_line_coding_t coding;

	tud_cdc_n_get_line_coding(itf, &coding);
	if (!dtr && coding.bit_rate == 1200)
		reboot_to_bootloader();
	usb_line_state(dtr, rts);
}

/* ----- descriptors ----- */

static const tusb_desc_device_t desc_device = {
	.bLength            = sizeof(tusb_desc_device_t),
	.bDescriptorType    = TUSB_DESC_DEVICE,
	.bcdUSB             = 0x0200,
	/* IAD for the CDC's two interfaces */
	.bDeviceClass       = TUSB_CLASS_MISC,
	.bDeviceSubClass    = MISC_SUBCLASS_COMMON,
	.bDeviceProtocol    = MISC_PROTOCOL_IAD,
	.bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
	.idVendor           = USB_VID,
	.idProduct          = USB_PID,
	.bcdDevice          = USB_BCD,
	.iManufacturer      = 1,
	.iProduct           = 2,
	.iSerialNumber      = 3,
	.bNumConfigurations = 1,
};

const uint8_t *tud_descriptor_device_cb(void)
{
	return (const uint8_t *)&desc_device;
}

enum { ITF_CDC = 0, ITF_CDC_DATA, ITF_TOTAL };

#define EP_CDC_NOTIF	0x81
#define EP_CDC_OUT	0x02
#define EP_CDC_IN	0x82
#define CONFIG_LEN	(TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t desc_config[] = {
	TUD_CONFIG_DESCRIPTOR(1, ITF_TOTAL, 0, CONFIG_LEN, 0x00, 100),
	TUD_CDC_DESCRIPTOR(ITF_CDC, 4, EP_CDC_NOTIF, 8, EP_CDC_OUT, EP_CDC_IN, 64),
};

const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
	(void)index;
	return desc_config;
}

static const char *const strings[] = {
	NULL,				/* 0: language, handled below */
	"grbl-wio",			/* 1: manufacturer */
	"grblHAL on Wio Terminal",	/* 2: product */
	NULL,				/* 3: serial, the chip's unique ID */
	"grblHAL serial",		/* 4: CDC interface */
};

/* the SAMD51's 128-bit serial number, in 4 words */
static void serial_number(char *out)
{
	static const uint32_t addr[4] = { 0x008061FC, 0x00806010, 0x00806014, 0x00806018 };
	static const char hex[] = "0123456789ABCDEF";
	int i, j;

	for (i = 0; i < 4; i++) {
		uint32_t w = *(const volatile uint32_t *)addr[i];

		for (j = 0; j < 8; j++)
			*out++ = hex[(w >> (28 - 4 * j)) & 15];
	}
	*out = 0;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
	static uint16_t desc[1 + 32];
	char serial[33];
	const char *s;
	int len, i;

	(void)langid;
	if (index == 0) {
		desc[1] = 0x0409;	/* English */
		len = 1;
	} else {
		if (index >= sizeof(strings) / sizeof(strings[0]))
			return NULL;
		s = strings[index];
		if (index == 3) {
			serial_number(serial);
			s = serial;
		}
		len = strlen(s);
		if (len > 32)
			len = 32;
		for (i = 0; i < len; i++)
			desc[1 + i] = s[i];
	}
	desc[0] = (TUSB_DESC_STRING << 8) | (2 * len + 2);
	return desc;
}
