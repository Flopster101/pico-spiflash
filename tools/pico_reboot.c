/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <libusb.h>

#include "pico_spi_protocol.h"

#define EP_OUT 0x01
#define EP_IN 0x82

int main(void) {
	libusb_context *ctx = NULL;
	if (libusb_init(&ctx) != 0) {
		fprintf(stderr, "pico_reboot: libusb_init failed\n");
		return 1;
	}

	libusb_device_handle *handle = libusb_open_device_with_vid_pid(ctx, PICO_SPI_VID, PICO_SPI_PID);
	if (handle == NULL) {
		fprintf(stderr, "pico_reboot: device %04x:%04x not found\n", PICO_SPI_VID, PICO_SPI_PID);
		libusb_exit(ctx);
		return 1;
	}

	libusb_detach_kernel_driver(handle, 0);
	if (libusb_claim_interface(handle, 0) != 0) {
		fprintf(stderr, "pico_reboot: failed to claim interface\n");
		libusb_close(handle);
		libusb_exit(ctx);
		return 1;
	}

	struct pico_spi_req req = {
		.cmd = PICO_SPI_CMD_REBOOT,
		.seq = 1,
	};
	int transferred = 0;
	int ret = libusb_bulk_transfer(handle, EP_OUT, (unsigned char *)&req, sizeof(req), &transferred, 1000);
	if (ret != 0 || transferred != (int)sizeof(req)) {
		fprintf(stderr, "pico_reboot: bulk OUT failed (%s)\n", libusb_error_name(ret));
	} else {
		uint8_t rsp[16];
		ret = libusb_bulk_transfer(handle, EP_IN, rsp, sizeof(rsp), &transferred, 1000);
		if (ret == 0 && transferred >= 2 && rsp[0] == PICO_SPI_OK) {
			printf("pico_reboot: device is rebooting into BOOTSEL\n");
		} else {
			fprintf(stderr, "pico_reboot: no valid response (%s)\n", libusb_error_name(ret));
		}
	}

	libusb_release_interface(handle, 0);
	libusb_close(handle);
	libusb_exit(ctx);
	return ret == 0 ? 0 : 1;
}
