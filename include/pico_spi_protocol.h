/* Shared bulk protocol for pico-spiflash firmware and flashrom driver. */
#ifndef PICO_SPI_PROTOCOL_H
#define PICO_SPI_PROTOCOL_H

#include <stdint.h>

#define PICO_SPI_VID 0x1209u
#define PICO_SPI_PID 0x5050u

#define PICO_SPI_PROTO_VERSION 1u
#define PICO_SPI_FW_MAJOR 0u
#define PICO_SPI_FW_MINOR 1u

enum pico_spi_cmd {
	PICO_SPI_CMD_INFO = 0x01,
	PICO_SPI_CMD_SET_CONFIG = 0x02,
	PICO_SPI_CMD_SPI_XFER = 0x03,
	PICO_SPI_CMD_SPI_BATCH = 0x04,
	PICO_SPI_CMD_PROGRAM = 0x05,
	PICO_SPI_CMD_ABORT = 0x06,
	PICO_SPI_CMD_REBOOT = 0x07,
};

enum pico_spi_status {
	PICO_SPI_OK = 0,
	PICO_SPI_ERR_CMD = 1,
	PICO_SPI_ERR_LEN = 2,
	PICO_SPI_ERR_SPI = 3,
	PICO_SPI_ERR_TIMEOUT = 4,
	PICO_SPI_ERR_OVERFLOW = 5,
	PICO_SPI_ERR_BUSY = 6,
	PICO_SPI_ERR_STATE = 7,
};

#define PICO_SPI_FLAG_POLL_WIP 0x01u

#define PICO_SPI_MAX_XFER (64u * 1024u)
#define PICO_SPI_MAX_READ (1024u * 1024u)
#define PICO_SPI_MAX_PROGRAM (64u * 1024u)
#define PICO_SPI_MAX_PAGE_SIZE 1024u

#define PICO_SPI_BATCH_MAX_FRAMES 32u
#define PICO_SPI_BATCH_MAX_BYTES (16u * 1024u)

#define PICO_SPI_CAP_PROGRAM 0x01u
#define PICO_SPI_CAP_BATCH 0x02u
#define PICO_SPI_CAP_POLL_WIP 0x04u
#define PICO_SPI_CAPS (PICO_SPI_CAP_PROGRAM | PICO_SPI_CAP_BATCH | PICO_SPI_CAP_POLL_WIP)

struct __attribute__((packed)) pico_spi_req {
	uint8_t cmd;
	uint8_t flags;
	uint16_t seq;
	uint32_t a0;
	uint32_t a1;
	uint32_t a2;
};

struct __attribute__((packed)) pico_spi_rsp {
	uint8_t status;
	uint8_t cmd;
	uint16_t seq;
	uint32_t value;
	uint32_t length;
	uint32_t reserved;
};

struct __attribute__((packed)) pico_spi_info {
	uint8_t proto_ver;
	uint8_t fw_major;
	uint8_t fw_minor;
	uint8_t caps;
	uint32_t max_xfer;
	uint32_t max_program;
	uint32_t max_read;
	uint32_t reserved;
};

struct __attribute__((packed)) pico_spi_frame_desc {
	uint16_t tx_len;
	uint16_t rx_len;
	uint32_t frame_flags;
};

#endif /* PICO_SPI_PROTOCOL_H */
