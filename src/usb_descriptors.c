#include "tusb.h"
#include "pico/unique_id.h"

#include <string.h>

static char usb_serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1] = "0000000000000000";

void usb_descriptors_init(void) {
	pico_get_unique_board_id_string(usb_serial, sizeof(usb_serial));
}

tusb_desc_device_t const desc_device = {
	.bLength = sizeof(tusb_desc_device_t),
	.bDescriptorType = TUSB_DESC_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = 0x00,
	.bDeviceSubClass = 0x00,
	.bDeviceProtocol = 0x00,
	.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
	.idVendor = 0x1209,
	.idProduct = 0x5050,
	.bcdDevice = 0x0100,
	.iManufacturer = 0x01,
	.iProduct = 0x02,
	.iSerialNumber = 0x03,
	.bNumConfigurations = 0x01,
};

uint8_t const *tud_descriptor_device_cb(void) {
	return (uint8_t const *)&desc_device;
}

enum {
	ITF_NUM_VENDOR = 0,
	ITF_NUM_TOTAL,
};

#define VENDOR_OUT_EP 0x01
#define VENDOR_IN_EP 0x82
#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN)

uint8_t const desc_configuration[CONFIG_TOTAL_LEN] = {
	TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0, 100),
	TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 0, VENDOR_OUT_EP, VENDOR_IN_EP, 64),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
	(void)index;
	return desc_configuration;
}

char const *string_desc_arr[] = {
	(const char[]){0x09, 0x04},
	"pico-spiflash",
	"Pico SPI Flash Programmer",
	usb_serial,
};

static uint16_t _desc_str[32];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
	(void)langid;
	uint8_t chr_count;

	if (index == 0) {
		memcpy(&_desc_str[1], string_desc_arr[0], 2);
		chr_count = 1;
	} else {
		if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) {
			return NULL;
		}
		const char *str = string_desc_arr[index];
		chr_count = (uint8_t)strlen(str);
		if (chr_count > 31) {
			chr_count = 31;
		}
		for (uint8_t i = 0; i < chr_count; i++) {
			_desc_str[1 + i] = (uint8_t)str[i];
		}
	}

	_desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
	return _desc_str;
}
