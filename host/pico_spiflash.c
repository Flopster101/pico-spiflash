/* SPDX-License-Identifier: GPL-2.0-or-later */

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include <libusb.h>

#include "platform/string.h"
#include "programmer.h"
#include "spi.h"
#include "log.h"
#include "usbdev.h"
#include "pico_spi_protocol.h"

#define PICO_SPIFLASH_EP_OUT 0x01
#define PICO_SPIFLASH_EP_IN 0x82

#define PICO_SPIFLASH_DEFAULT_SPEED 25000000u
#define PICO_SPIFLASH_MAX_SPEED 100000000u

#define PICO_SPIFLASH_TIMEOUT_MS 2000u
#define PICO_SPIFLASH_RW_TIMEOUT_MS 10000u

struct pico_spiflash_data {
	struct libusb_context *libusb_ctx;
	struct libusb_device_handle *libusb_handle;
	uint16_t seq;
	bool status_cached;
	uint8_t cached_status;
};

static const struct dev_entry devs_pico_spiflash[] = {
	{ PICO_SPI_VID, PICO_SPI_PID, OK, "pico-spiflash", "RP2040 SPI flash programmer" },
	{ 0 },
};

static uint16_t next_seq(struct pico_spiflash_data *data) {
	uint16_t seq = data->seq++;
	if (data->seq == 0) {
		data->seq = 1;
	}
	return seq;
}

static int bulk_out(struct pico_spiflash_data *data, const uint8_t *buf, uint32_t len,
		    unsigned int timeout_ms) {
	uint32_t sent = 0;

	while (sent < len) {
		int transferred = 0;
		int ret = libusb_bulk_transfer(data->libusb_handle, PICO_SPIFLASH_EP_OUT,
					       (unsigned char *)(buf + sent),
					       (int)(len - sent), &transferred, timeout_ms);
		if (ret != 0) {
			msg_perr("pico_spiflash: USB bulk OUT failed (%s)\n",
				 libusb_error_name(ret));
			return -1;
		}
		if (transferred <= 0) {
			msg_perr("pico_spiflash: USB bulk OUT transferred no data\n");
			return -1;
		}
		sent += (uint32_t)transferred;
	}
	return 0;
}

static int pico_transact(struct pico_spiflash_data *data, const struct pico_spi_req *req,
			 const uint8_t *tx_payload, uint32_t tx_len,
			 uint32_t rx_len, uint8_t *rx_payload,
			 unsigned int timeout_ms, struct pico_spi_rsp *rsp_out) {
	uint8_t *tx_buf = NULL;
	uint8_t *rx_buf = NULL;
	int rc = -1;

	const uint32_t out_len = (uint32_t)sizeof(*req) + tx_len;
	if (tx_len != 0) {
		tx_buf = malloc(out_len);
		if (tx_buf == NULL) {
			msg_perr("pico_spiflash: out of memory\n");
			return -1;
		}
		memcpy(tx_buf, req, sizeof(*req));
		memcpy(tx_buf + sizeof(*req), tx_payload, tx_len);
	} else {
		tx_buf = malloc(sizeof(*req));
		if (tx_buf == NULL) {
			msg_perr("pico_spiflash: out of memory\n");
			return -1;
		}
		memcpy(tx_buf, req, sizeof(*req));
	}

	if (bulk_out(data, tx_buf, out_len, timeout_ms) != 0) {
		goto out;
	}

	const uint32_t expected = (uint32_t)sizeof(struct pico_spi_rsp) + rx_len;
	/* Pad full-packet responses so the terminating ZLP ends the transfer. */
	const uint32_t request_len = expected + ((expected % 64u == 0u) ? 1u : 0u);
	rx_buf = malloc(request_len);
	if (rx_buf == NULL) {
		msg_perr("pico_spiflash: out of memory\n");
		goto out;
	}

	int transferred = 0;
	int ret = libusb_bulk_transfer(data->libusb_handle, PICO_SPIFLASH_EP_IN,
				       rx_buf, (int)request_len, &transferred,
				       timeout_ms);
	if (ret != 0) {
		msg_perr("pico_spiflash: USB bulk IN failed (%s)\n",
			 libusb_error_name(ret));
		goto out;
	}
	if (transferred < (int)sizeof(struct pico_spi_rsp)) {
		msg_perr("pico_spiflash: short USB response (%d bytes)\n", transferred);
		goto out;
	}

	memcpy(rsp_out, rx_buf, sizeof(*rsp_out));
	if (rsp_out->seq != req->seq) {
		msg_perr("pico_spiflash: response sequence mismatch (got %u, want %u)\n",
			 rsp_out->seq, req->seq);
		goto out;
	}
	if (rsp_out->status != PICO_SPI_OK) {
		msg_perr("pico_spiflash: command 0x%02x failed with status %u (value 0x%08" PRIx32 ")\n",
			 req->cmd, rsp_out->status, rsp_out->value);
		goto out;
	}
	if ((uint32_t)transferred != expected) {
		msg_perr("pico_spiflash: unexpected USB response length %d (expected %" PRIu32 ")\n",
			 transferred, expected);
		goto out;
	}
	if (rx_len != 0 && rx_payload != NULL) {
		memcpy(rx_payload, rx_buf + sizeof(struct pico_spi_rsp), rx_len);
	}
	rc = 0;

out:
	free(tx_buf);
	free(rx_buf);
	return rc;
}

static bool opcode_sets_wip(uint8_t opcode) {
	switch (opcode) {
	case 0x01: /* WRSR */
	case 0x02: /* PAGE PROGRAM */
	case 0x11: /* WRSR3 */
	case 0x12: /* 4-byte PAGE PROGRAM */
	case 0x20: /* SECTOR ERASE */
	case 0x21: /* 4-byte SECTOR ERASE */
	case 0x31: /* WRSR2 */
	case 0x50:
	case 0x52:
	case 0x53:
	case 0x5c:
	case 0x81:
	case 0xc4:
	case 0xd7:
	case 0xd8:
	case 0xdb:
	case 0xdc:
		return true;
	default:
		return false;
	}
}

static uint32_t opcode_poll_timeout(uint8_t opcode) {
	switch (opcode) {
	case 0x20:
	case 0x21:
	case 0xdb:
		return 30000u;
	case 0x50:
	case 0x52:
	case 0x53:
	case 0x5c:
	case 0x81:
	case 0xc4:
	case 0xd7:
	case 0xd8:
	case 0xdc:
		return 600000u;
	default:
		return 5000u;
	}
}

static int pico_spi_command(const struct flashctx *flash, unsigned int writecnt,
			    unsigned int readcnt, const unsigned char *writearr,
			    unsigned char *readarr) {
	struct pico_spiflash_data *data = flash->mst->spi.data;

	if (writecnt == 1 && readcnt == 1 && writearr[0] == 0x05 && data->status_cached) {
		readarr[0] = data->cached_status;
		data->status_cached = false;
		return 0;
	}
	data->status_cached = false;

	if (writecnt > PICO_SPI_MAX_XFER || readcnt > PICO_SPI_MAX_READ) {
		return SPI_INVALID_LENGTH;
	}

	uint8_t flags = 0;
	uint32_t poll_timeout = 0;
	if (readcnt == 0 && writecnt > 0 && opcode_sets_wip(writearr[0])) {
		flags |= PICO_SPI_FLAG_POLL_WIP;
		poll_timeout = opcode_poll_timeout(writearr[0]);
	}

	struct pico_spi_req req = {
		.cmd = PICO_SPI_CMD_SPI_XFER,
		.flags = flags,
		.seq = next_seq(data),
		.a0 = writecnt,
		.a1 = readcnt,
		.a2 = poll_timeout,
	};
	unsigned int timeout_ms = poll_timeout != 0 ? poll_timeout + 5000u : PICO_SPIFLASH_TIMEOUT_MS;
	if (readcnt != 0 && timeout_ms < PICO_SPIFLASH_RW_TIMEOUT_MS) {
		timeout_ms = PICO_SPIFLASH_RW_TIMEOUT_MS;
	}

	struct pico_spi_rsp rsp;
	int ret = pico_transact(data, &req, writearr, writecnt, readcnt, readarr,
				timeout_ms, &rsp);
	if (ret == 0 && (flags & PICO_SPI_FLAG_POLL_WIP)) {
		data->status_cached = true;
		data->cached_status = (uint8_t)rsp.value;
	}
	return ret == 0 ? 0 : SPI_GENERIC_ERROR;
}

static int pico_spi_multicommand_slow(const struct flashctx *flash, struct spi_command *cmds) {
	for (; (cmds->writecnt || cmds->readcnt); cmds++) {
		int ret = pico_spi_command(flash, cmds->writecnt, cmds->readcnt,
					   cmds->writearr, cmds->readarr);
		if (ret != 0) {
			return ret;
		}
	}
	return 0;
}

static int pico_spi_multicommand(const struct flashctx *flash, struct spi_command *cmds) {
	struct pico_spiflash_data *data = flash->mst->spi.data;
	data->status_cached = false;
	size_t count = 0;
	uint32_t tx_total = 0;
	uint32_t rx_total = 0;

	for (struct spi_command *c = cmds; (c->writecnt || c->readcnt); c++) {
		count++;
		if (c->writecnt > UINT16_MAX || c->readcnt > UINT16_MAX) {
			return SPI_INVALID_LENGTH;
		}
		if (count > PICO_SPI_BATCH_MAX_FRAMES ||
		    c->writecnt > PICO_SPI_BATCH_MAX_BYTES ||
		    c->readcnt > PICO_SPI_BATCH_MAX_BYTES ||
		    tx_total > PICO_SPI_BATCH_MAX_BYTES - c->writecnt ||
		    rx_total > PICO_SPI_BATCH_MAX_BYTES - c->readcnt) {
			return pico_spi_multicommand_slow(flash, cmds);
		}
		tx_total += c->writecnt;
		rx_total += c->readcnt;
	}

	if (count == 0) {
		return 0;
	}

	const size_t payload_len = count * sizeof(struct pico_spi_frame_desc) + tx_total;
	uint8_t *payload = malloc(payload_len);
	if (payload == NULL) {
		msg_perr("pico_spiflash: out of memory\n");
		return SPI_GENERIC_ERROR;
	}
	uint8_t *rx_buf = rx_total != 0 ? malloc(rx_total) : NULL;
	if (rx_total != 0 && rx_buf == NULL) {
		free(payload);
		msg_perr("pico_spiflash: out of memory\n");
		return SPI_GENERIC_ERROR;
	}

	size_t off = 0;
	struct spi_command *last = NULL;
	for (struct spi_command *c = cmds; (c->writecnt || c->readcnt); c++) {
		struct pico_spi_frame_desc desc = {
			.tx_len = (uint16_t)c->writecnt,
			.rx_len = (uint16_t)c->readcnt,
			.frame_flags = 0,
		};
		memcpy(payload + off, &desc, sizeof(desc));
		off += sizeof(desc);
		if (c->writecnt != 0) {
			memcpy(payload + off, c->writearr, c->writecnt);
			off += c->writecnt;
		}
		last = c;
	}

	uint8_t flags = 0;
	uint32_t poll_timeout = 0;
	if (last != NULL && last->readcnt == 0 && last->writecnt > 0 &&
	    opcode_sets_wip(last->writearr[0])) {
		flags |= PICO_SPI_FLAG_POLL_WIP;
		poll_timeout = opcode_poll_timeout(last->writearr[0]);
	}

	struct pico_spi_req req = {
		.cmd = PICO_SPI_CMD_SPI_BATCH,
		.flags = flags,
		.seq = next_seq(data),
		.a0 = (uint32_t)count,
		.a1 = flags,
		.a2 = poll_timeout,
	};
	unsigned int timeout_ms = poll_timeout != 0 ? poll_timeout + 5000u : PICO_SPIFLASH_TIMEOUT_MS;
	if (rx_total != 0 && timeout_ms < PICO_SPIFLASH_RW_TIMEOUT_MS) {
		timeout_ms = PICO_SPIFLASH_RW_TIMEOUT_MS;
	}

	struct pico_spi_rsp rsp;
	int ret = pico_transact(data, &req, payload, (uint32_t)payload_len, rx_total,
				rx_buf, timeout_ms, &rsp);
	if (ret == 0 && rx_total != 0) {
		uint32_t rx_off = 0;
		for (struct spi_command *c = cmds; (c->writecnt || c->readcnt); c++) {
			if (c->readcnt != 0) {
				memcpy(c->readarr, rx_buf + rx_off, c->readcnt);
				rx_off += c->readcnt;
			}
		}
	}
	if (ret == 0 && (flags & PICO_SPI_FLAG_POLL_WIP)) {
		data->status_cached = true;
		data->cached_status = (uint8_t)rsp.value;
	}

	free(payload);
	free(rx_buf);
	return ret == 0 ? 0 : SPI_GENERIC_ERROR;
}

static int pico_spi_write_256(struct flashctx *flash, const uint8_t *buf,
			      unsigned int start, unsigned int len) {
	struct pico_spiflash_data *data = flash->mst->spi.data;
	const struct flashchip *chip = flash->chip;
	const unsigned int page_size = chip->page_size;

	if (len == 0) {
		return 0;
	}
	data->status_cached = false;

	if ((chip->feature_bits & (FEATURE_ADDR_2BYTE | FEATURE_4BA_EAR_ANY)) ||
	    page_size == 0 || page_size > PICO_SPI_MAX_PAGE_SIZE) {
		return default_spi_write_256(flash, buf, start, len);
	}

	const bool native_4ba = (chip->feature_bits & FEATURE_4BA_WRITE) && spi_master_4ba(flash);
	const uint8_t opcode = native_4ba ? JEDEC_BYTE_PROGRAM_4BA : JEDEC_BYTE_PROGRAM;
	const uint8_t addr_len = (native_4ba || flash->in_4ba_mode) ? 4u : 3u;

	if (!native_4ba && !flash->in_4ba_mode &&
	    ((uint64_t)start + len) > (16u * 1024u * 1024u)) {
		return default_spi_write_256(flash, buf, start, len);
	}

	unsigned int chunk = PICO_SPI_MAX_PROGRAM;
	if (chunk > page_size) {
		chunk -= chunk % page_size;
	} else {
		chunk = page_size;
	}
	if (chunk == 0) {
		chunk = page_size;
	}

	uint32_t addr = start;
	unsigned int remaining = len;
	const uint8_t *p = buf;

	while (remaining != 0) {
		const unsigned int page_off = addr % page_size;
		const unsigned int max_chunk = chunk - page_off;
		const unsigned int to_send = remaining < max_chunk ? remaining : max_chunk;

		struct pico_spi_req req = {
			.cmd = PICO_SPI_CMD_PROGRAM,
			.flags = PICO_SPI_FLAG_POLL_WIP,
			.seq = next_seq(data),
			.a0 = addr,
			.a1 = to_send,
			.a2 = (uint32_t)opcode |
			      ((uint32_t)addr_len << 8) |
			      ((uint32_t)page_size << 16),
		};
		struct pico_spi_rsp rsp;
		if (pico_transact(data, &req, p, to_send, 0, NULL,
				  PICO_SPIFLASH_RW_TIMEOUT_MS, &rsp) != 0) {
			return SPI_GENERIC_ERROR;
		}

		update_progress(flash, FLASHROM_PROGRESS_WRITE, to_send);
		addr += to_send;
		p += to_send;
		remaining -= to_send;
	}

	return 0;
}

static int pico_spiflash_shutdown(void *data_ptr) {
	struct pico_spiflash_data *data = data_ptr;
	if (data == NULL) {
		return 0;
	}
	if (data->libusb_handle != NULL) {
		libusb_release_interface(data->libusb_handle, 0);
		libusb_attach_kernel_driver(data->libusb_handle, 0);
		libusb_close(data->libusb_handle);
	}
	if (data->libusb_ctx != NULL) {
		libusb_exit(data->libusb_ctx);
	}
	free(data);
	return 0;
}

static int parse_spispeed(const char *str, uint32_t *out_hz) {
	errno = 0;
	char *end = NULL;
	unsigned long value = strtoul(str, &end, 10);
	if (errno != 0 || end == str) {
		msg_perr("pico_spiflash: invalid spispeed \"%s\"\n", str);
		return -1;
	}

	uint64_t hz = value;
	if (*end == '\0' || strcasecmp(end, "hz") == 0) {
		hz = (uint64_t)value;
	} else if (strcasecmp(end, "khz") == 0 || strcasecmp(end, "k") == 0) {
		hz = (uint64_t)value * 1000u;
	} else if (strcasecmp(end, "mhz") == 0 || strcasecmp(end, "m") == 0) {
		hz = (uint64_t)value * 1000000u;
	} else {
		msg_perr("pico_spiflash: invalid spispeed unit \"%s\" (use hz, khz, MHz or M)\n", end);
		return -1;
	}

	if (hz == 0 || hz > PICO_SPIFLASH_MAX_SPEED) {
		msg_perr("pico_spiflash: spispeed out of range\n");
		return -1;
	}
	*out_hz = (uint32_t)hz;
	return 0;
}

static const struct spi_master spi_master_pico_spiflash = {
	.features = SPI_MASTER_4BA,
	.io_voltage = 3300,
	.max_data_read = PICO_SPI_MAX_READ,
	.max_data_write = MAX_DATA_WRITE_UNLIMITED,
	.command = pico_spi_command,
	.multicommand = pico_spi_multicommand,
	.read = default_spi_read,
	.write_256 = pico_spi_write_256,
	.write_aai = default_spi_write_aai,
	.shutdown = pico_spiflash_shutdown,
};

static int pico_spiflash_init(const struct programmer_cfg *cfg) {
	struct pico_spiflash_data *data = calloc(1, sizeof(*data));
	if (data == NULL) {
		msg_perr("pico_spiflash: failed to allocate driver data\n");
		return ERROR_OOM;
	}
	data->seq = 1;

	int ret = libusb_init(&data->libusb_ctx);
	if (ret != 0) {
		msg_perr("pico_spiflash: libusb_init failed (%s)\n", libusb_error_name(ret));
		free(data);
		return -1;
	}

#if LIBUSB_API_VERSION < 0x01000106
	libusb_set_debug(data->libusb_ctx, 3);
#else
	libusb_set_option(data->libusb_ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_WARNING);
#endif

	char *serial = extract_programmer_param_str(cfg, "serial");
	struct libusb_device_handle *handle = NULL;
	if (serial != NULL && serial[0] != '\0') {
		handle = usb_dev_get_by_vid_pid_serial(data->libusb_ctx, PICO_SPI_VID, PICO_SPI_PID, serial);
	} else {
		handle = libusb_open_device_with_vid_pid(data->libusb_ctx, PICO_SPI_VID, PICO_SPI_PID);
	}
	free(serial);
	if (handle == NULL) {
		msg_perr("pico_spiflash: couldn't open device %04x:%04x\n", PICO_SPI_VID, PICO_SPI_PID);
		goto err_ctx;
	}

	ret = libusb_detach_kernel_driver(handle, 0);
	if (ret != 0 && ret != LIBUSB_ERROR_NOT_FOUND) {
		msg_pwarn("pico_spiflash: cannot detach existing USB driver (%s)\n",
			  libusb_error_name(ret));
	}
	ret = libusb_claim_interface(handle, 0);
	if (ret != 0) {
		msg_perr("pico_spiflash: failed to claim interface 0 (%s)\n", libusb_error_name(ret));
		goto err_handle;
	}
	data->libusb_handle = handle;

	uint32_t speed = PICO_SPIFLASH_DEFAULT_SPEED;
	char *tmp = extract_programmer_param_str(cfg, "spispeed");
	if (tmp != NULL) {
		int rc = parse_spispeed(tmp, &speed);
		free(tmp);
		if (rc != 0) {
			goto err_handle;
		}
	}

	uint8_t mode = 0;
	tmp = extract_programmer_param_str(cfg, "spimode");
	if (tmp != NULL) {
		char *end = NULL;
		errno = 0;
		unsigned long value = strtoul(tmp, &end, 10);
		if (errno != 0 || end == tmp || *end != '\0' || value > 3) {
			msg_perr("pico_spiflash: invalid spimode \"%s\" (use 0..3)\n", tmp);
			free(tmp);
			goto err_handle;
		}
		mode = (uint8_t)value;
		free(tmp);
	}

	struct pico_spi_req info_req = {
		.cmd = PICO_SPI_CMD_INFO,
		.seq = next_seq(data),
	};
	struct pico_spi_rsp rsp;
	struct pico_spi_info info;
	if (pico_transact(data, &info_req, NULL, 0, sizeof(info), (uint8_t *)&info,
			  PICO_SPIFLASH_TIMEOUT_MS, &rsp) != 0) {
		goto err_handle;
	}
	if (info.proto_ver != PICO_SPI_PROTO_VERSION) {
		msg_perr("pico_spiflash: unsupported protocol version %u (expected %u)\n",
			 info.proto_ver, PICO_SPI_PROTO_VERSION);
		goto err_handle;
	}

	struct pico_spi_req cfg_req = {
		.cmd = PICO_SPI_CMD_SET_CONFIG,
		.seq = next_seq(data),
		.a0 = speed,
		.a1 = mode,
	};
	if (pico_transact(data, &cfg_req, NULL, 0, 0, NULL,
			  PICO_SPIFLASH_TIMEOUT_MS, &rsp) != 0) {
		goto err_handle;
	}
	msg_pinfo("pico_spiflash: SPI configured at %" PRIu32 " Hz (mode %u)\n",
		  rsp.value, mode);

	int rc = register_spi_master(&spi_master_pico_spiflash, data);
	if (rc != 0) {
		goto err_handle;
	}
	return 0;

err_handle:
	libusb_release_interface(handle, 0);
	libusb_attach_kernel_driver(handle, 0);
	libusb_close(handle);
err_ctx:
	libusb_exit(data->libusb_ctx);
	free(data);
	return -1;
}

const struct programmer_entry programmer_pico_spiflash = {
	.name = "pico_spiflash",
	.type = USB,
	.devs.dev = devs_pico_spiflash,
	.init = pico_spiflash_init,
};
