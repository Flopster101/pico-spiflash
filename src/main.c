#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico_spi_protocol.h"
#include "spi_flash.h"
#include "tusb.h"

#define USB_WRITE_TIMEOUT_MS 5000u
#define USB_PAYLOAD_TIMEOUT_MS 10000u
#define DEFAULT_POLL_TIMEOUT_MS 5000u

static bool usb_read_exact(uint8_t *buf, uint32_t len, uint32_t timeout_ms) {
	uint32_t got = 0;
	absolute_time_t deadline = make_timeout_time_ms(timeout_ms);

	while (got < len) {
		tud_task();
		uint32_t avail = tud_vendor_available();
		if (avail != 0) {
			uint32_t want = len - got;
			if (want > avail) {
				want = avail;
			}
			uint32_t n = tud_vendor_read(buf + got, want);
			got += n;
			if (n != 0) {
				deadline = make_timeout_time_ms(timeout_ms);
			}
		} else if (time_reached(deadline)) {
			return false;
		}
	}
	return true;
}

static bool usb_write_all(const uint8_t *buf, uint32_t len) {
	uint32_t sent = 0;
	absolute_time_t deadline = make_timeout_time_ms(USB_WRITE_TIMEOUT_MS);

	while (sent < len) {
		tud_task();
		uint32_t avail = tud_vendor_write_available();
		if (avail != 0) {
			uint32_t want = len - sent;
			if (want > avail) {
				want = avail;
			}
			uint32_t n = tud_vendor_write(buf + sent, want);
			sent += n;
			if (n != 0) {
				deadline = make_timeout_time_ms(USB_WRITE_TIMEOUT_MS);
			}
		} else if (time_reached(deadline)) {
			return false;
		}
	}
	return true;
}

static void usb_write_finish(void) {
	tud_vendor_write_flush();
}

static void send_rsp_header(uint8_t cmd, uint16_t seq, uint8_t status, uint32_t value, uint32_t length) {
	struct pico_spi_rsp rsp = {
		.status = status,
		.cmd = cmd,
		.seq = seq,
		.value = value,
		.length = length,
		.reserved = 0,
	};
	(void)usb_write_all((const uint8_t *)&rsp, sizeof(rsp));
}

static void send_error(uint8_t cmd, uint16_t seq, uint8_t status, uint32_t value) {
	send_rsp_header(cmd, seq, status, value, 0);
	usb_write_finish();
}

static void drain_payload(uint32_t len) {
	uint8_t scratch[64];
	while (len != 0) {
		uint32_t n = len > sizeof(scratch) ? sizeof(scratch) : len;
		if (!usb_read_exact(scratch, n, USB_PAYLOAD_TIMEOUT_MS)) {
			return;
		}
		len -= n;
	}
}

static void handle_info(const struct pico_spi_req *req) {
	struct pico_spi_info info = {
		.proto_ver = PICO_SPI_PROTO_VERSION,
		.fw_major = PICO_SPI_FW_MAJOR,
		.fw_minor = PICO_SPI_FW_MINOR,
		.caps = PICO_SPI_CAPS,
		.max_xfer = PICO_SPI_MAX_XFER,
		.max_program = PICO_SPI_MAX_PROGRAM,
		.max_read = PICO_SPI_MAX_READ,
		.reserved = 0,
	};
	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, 0, sizeof(info));
	(void)usb_write_all((const uint8_t *)&info, sizeof(info));
	usb_write_finish();
}

static void handle_set_config(const struct pico_spi_req *req) {
	uint32_t speed = req->a0;
	uint8_t mode = (uint8_t)req->a1;
	if (mode > 3) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_LEN, 0);
		return;
	}
	uint32_t actual = spi_flash_set_config(speed, mode);
	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, actual, 0);
	usb_write_finish();
}

static void handle_spi_xfer(const struct pico_spi_req *req) {
	uint32_t tx_len = req->a0;
	uint32_t rx_len = req->a1;
	uint32_t timeout = req->a2;
	uint8_t buf[512];
	static uint8_t dma_buf[2][SPI_FLASH_DMA_CHUNK];

	if (tx_len > PICO_SPI_MAX_XFER || rx_len > PICO_SPI_MAX_READ) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_LEN, 0);
		return;
	}
	if ((req->flags & PICO_SPI_FLAG_POLL_WIP) && rx_len != 0) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_LEN, 0);
		return;
	}

	spi_flash_cs_low();
	uint32_t left = tx_len;
	while (left != 0) {
		uint32_t n = left > sizeof(buf) ? sizeof(buf) : left;
		if (!usb_read_exact(buf, n, USB_PAYLOAD_TIMEOUT_MS)) {
			spi_flash_abort();
			send_error(req->cmd, req->seq, PICO_SPI_ERR_STATE, 0);
			return;
		}
		spi_flash_write(buf, n);
		left -= n;
	}

	if (rx_len == 0) {
		spi_flash_cs_high();
		uint32_t value = 0;
		uint8_t status = 0;
		if (req->flags & PICO_SPI_FLAG_POLL_WIP) {
			uint32_t poll_ms = timeout != 0 ? timeout : DEFAULT_POLL_TIMEOUT_MS;
			if (spi_flash_wait_wip(poll_ms, &status) != 0) {
				send_error(req->cmd, req->seq, PICO_SPI_ERR_TIMEOUT, status);
				return;
			}
			value = status;
		}
		send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, value, 0);
		usb_write_finish();
		return;
	}

	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, 0, rx_len);
	if (rx_len <= 64) {
		spi_flash_read(0xFF, buf, rx_len);
		if (!usb_write_all(buf, rx_len)) {
			spi_flash_abort();
			return;
		}
	} else {
		uint32_t offset = 0;
		uint32_t cur_len = rx_len > sizeof(dma_buf[0]) ? sizeof(dma_buf[0]) : rx_len;
		uint8_t cur = 0;
		spi_flash_read_dma_start(dma_buf[cur], cur_len);
		offset = cur_len;
		while (cur_len != 0) {
			while (spi_flash_read_dma_busy()) {
				tud_task();
			}
			uint32_t next_len = 0;
			if (offset < rx_len) {
				next_len = rx_len - offset;
				if (next_len > sizeof(dma_buf[0])) {
					next_len = sizeof(dma_buf[0]);
				}
				spi_flash_read_dma_start(dma_buf[cur ^ 1], next_len);
				offset += next_len;
			}
			if (!usb_write_all(dma_buf[cur], cur_len)) {
				spi_flash_abort();
				return;
			}
			cur ^= 1;
			cur_len = next_len;
		}
	}
	spi_flash_cs_high();
	usb_write_finish();
}

struct batch_frame {
	struct pico_spi_frame_desc desc;
	uint32_t tx_off;
	uint32_t rx_off;
};

static struct batch_frame batch_frames[PICO_SPI_BATCH_MAX_FRAMES];
static uint8_t batch_tx[PICO_SPI_BATCH_MAX_BYTES];
static uint8_t batch_rx[PICO_SPI_BATCH_MAX_BYTES];

static void handle_spi_batch(const struct pico_spi_req *req) {
	uint32_t count = req->a0;
	uint32_t timeout = req->a2;

	if (count == 0 || count > PICO_SPI_BATCH_MAX_FRAMES) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_LEN, 0);
		return;
	}

	uint32_t tx_total = 0;
	uint32_t rx_total = 0;
	bool overflow = false;

	for (uint32_t i = 0; i < count; i++) {
		struct pico_spi_frame_desc desc;
		if (!usb_read_exact((uint8_t *)&desc, sizeof(desc), USB_PAYLOAD_TIMEOUT_MS)) {
			spi_flash_abort();
			send_error(req->cmd, req->seq, PICO_SPI_ERR_STATE, i);
			return;
		}
		batch_frames[i].desc = desc;
		batch_frames[i].tx_off = tx_total;
		batch_frames[i].rx_off = rx_total;

		if ((uint32_t)desc.tx_len > PICO_SPI_BATCH_MAX_BYTES ||
		    tx_total > PICO_SPI_BATCH_MAX_BYTES - desc.tx_len ||
		    (uint32_t)desc.rx_len > PICO_SPI_BATCH_MAX_BYTES ||
		    rx_total > PICO_SPI_BATCH_MAX_BYTES - desc.rx_len) {
			overflow = true;
		}

		if (!overflow) {
			if (!usb_read_exact(batch_tx + tx_total, desc.tx_len, USB_PAYLOAD_TIMEOUT_MS)) {
				spi_flash_abort();
				send_error(req->cmd, req->seq, PICO_SPI_ERR_STATE, i);
				return;
			}
			tx_total += desc.tx_len;
			rx_total += desc.rx_len;
		} else {
			drain_payload(desc.tx_len);
		}
	}

	if (overflow) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_OVERFLOW, 0);
		return;
	}

	for (uint32_t i = 0; i < count; i++) {
		const struct batch_frame *f = &batch_frames[i];
		spi_flash_cs_low();
		if (f->desc.tx_len != 0) {
			spi_flash_write(batch_tx + f->tx_off, f->desc.tx_len);
		}
		if (f->desc.rx_len != 0) {
			spi_flash_read(0xFF, batch_rx + f->rx_off, f->desc.rx_len);
		}
		spi_flash_cs_high();
	}

	uint8_t last_status = 0;
	if (req->flags & PICO_SPI_FLAG_POLL_WIP) {
		uint32_t poll_ms = timeout != 0 ? timeout : DEFAULT_POLL_TIMEOUT_MS;
		if (spi_flash_wait_wip(poll_ms, &last_status) != 0) {
			send_error(req->cmd, req->seq, PICO_SPI_ERR_TIMEOUT, last_status);
			return;
		}
	}

	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, last_status, rx_total);
	if (rx_total != 0) {
		(void)usb_write_all(batch_rx, rx_total);
	}
	usb_write_finish();
}

static void handle_program(const struct pico_spi_req *req) {
	uint32_t addr = req->a0;
	uint32_t len = req->a1;
	uint8_t opcode = (uint8_t)(req->a2 & 0xFFu);
	uint8_t addr_len = (uint8_t)((req->a2 >> 8) & 0xFFu);
	uint16_t page_size = (uint16_t)((req->a2 >> 16) & 0xFFFFu);
	static uint8_t page_buf[PICO_SPI_MAX_PAGE_SIZE];

	if (page_size == 0) {
		page_size = 256;
	}
	if (len > PICO_SPI_MAX_PROGRAM || addr_len < 2 || addr_len > 4 ||
	    page_size > PICO_SPI_MAX_PAGE_SIZE) {
		send_error(req->cmd, req->seq, PICO_SPI_ERR_LEN, 0);
		return;
	}

	uint32_t remaining = len;
	uint32_t current = addr;
	uint8_t last_status = 0;

	while (remaining != 0) {
		uint32_t offset = current % page_size;
		uint32_t chunk = page_size - offset;
		if (chunk > remaining) {
			chunk = remaining;
		}
		if (!usb_read_exact(page_buf, chunk, USB_PAYLOAD_TIMEOUT_MS)) {
			spi_flash_abort();
			send_error(req->cmd, req->seq, PICO_SPI_ERR_STATE, current);
			return;
		}

		const uint8_t wren = 0x06;
		spi_flash_cs_low();
		spi_flash_write(&wren, 1);
		spi_flash_cs_high();

		uint8_t hdr[5];
		hdr[0] = opcode;
		uint32_t a = current;
		for (int i = (int)addr_len - 1; i >= 0; i--) {
			hdr[1 + i] = (uint8_t)(a & 0xFFu);
			a >>= 8;
		}

		spi_flash_cs_low();
		spi_flash_write(hdr, 1 + addr_len);
		spi_flash_write(page_buf, chunk);
		spi_flash_cs_high();

		if (spi_flash_wait_wip(5000, &last_status) != 0) {
			drain_payload(remaining - chunk);
			send_error(req->cmd, req->seq, PICO_SPI_ERR_TIMEOUT, current);
			return;
		}

		current += chunk;
		remaining -= chunk;
	}

	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, last_status, 0);
	usb_write_finish();
}

static void handle_abort(const struct pico_spi_req *req) {
	spi_flash_abort();
	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, 0, 0);
	usb_write_finish();
}

static void handle_reboot(const struct pico_spi_req *req) {
	spi_flash_abort();
	send_rsp_header(req->cmd, req->seq, PICO_SPI_OK, 0, 0);
	usb_write_finish();
	/* Let the host receive the response before reset. */
	for (uint32_t i = 0; i < 50; i++) {
		tud_task();
		sleep_us(1000);
	}
	reset_usb_boot(0, 0);
}

static void handle_request(const struct pico_spi_req *req) {
	switch (req->cmd) {
	case PICO_SPI_CMD_INFO:
		handle_info(req);
		break;
	case PICO_SPI_CMD_SET_CONFIG:
		handle_set_config(req);
		break;
	case PICO_SPI_CMD_SPI_XFER:
		handle_spi_xfer(req);
		break;
	case PICO_SPI_CMD_SPI_BATCH:
		handle_spi_batch(req);
		break;
	case PICO_SPI_CMD_PROGRAM:
		handle_program(req);
		break;
	case PICO_SPI_CMD_ABORT:
		handle_abort(req);
		break;
	case PICO_SPI_CMD_REBOOT:
		handle_reboot(req);
		break;
	default:
		send_error(req->cmd, req->seq, PICO_SPI_ERR_CMD, 0);
		break;
	}
}

void usb_descriptors_init(void);

void tud_umount_cb(void) {
	spi_flash_abort();
}

int main(void) {
	usb_descriptors_init();
	spi_flash_init();
	tusb_init();

	for (;;) {
		tud_task();
		if (tud_vendor_available() >= sizeof(struct pico_spi_req)) {
			struct pico_spi_req req;
			if (usb_read_exact((uint8_t *)&req, sizeof(req), 1000)) {
				handle_request(&req);
			}
		} else {
			tight_loop_contents();
		}
	}
}
