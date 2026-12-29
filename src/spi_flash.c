#include "spi_flash.h"

#include <stdbool.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"
#include "tusb.h"

#include <string.h>

#define SPI_INST spi0
#define DEFAULT_SPI_HZ (25u * 1000u * 1000u)
#define MIN_SPI_HZ 2000u
#define SPI_DMA_MAX_CHUNK SPI_FLASH_DMA_CHUNK

static int dma_tx_ch = -1;
static int dma_rx_ch = -1;
static uint8_t dma_ff_buf[SPI_DMA_MAX_CHUNK];

void spi_flash_init(void) {
	gpio_init(PIN_SPI_CS_N);
	gpio_put(PIN_SPI_CS_N, 1);
	gpio_set_dir(PIN_SPI_CS_N, GPIO_OUT);

	gpio_set_function(PIN_SPI_SCK, GPIO_FUNC_SPI);
	gpio_set_function(PIN_SPI_TX, GPIO_FUNC_SPI);
	gpio_set_function(PIN_SPI_RX, GPIO_FUNC_SPI);

	spi_init(SPI_INST, DEFAULT_SPI_HZ);
	spi_set_format(SPI_INST, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

	memset(dma_ff_buf, 0xFF, sizeof(dma_ff_buf));
	dma_tx_ch = dma_claim_unused_channel(true);
	dma_rx_ch = dma_claim_unused_channel(true);
}

uint32_t spi_flash_set_config(uint32_t speed_hz, uint8_t mode) {
	const uint32_t max_hz = clock_get_hz(clk_peri) / 2u;
	if (speed_hz == 0 || speed_hz > max_hz) {
		speed_hz = (speed_hz == 0) ? DEFAULT_SPI_HZ : max_hz;
	}
	if (speed_hz < MIN_SPI_HZ) {
		speed_hz = MIN_SPI_HZ;
	}

	const spi_cpol_t cpol = (mode & 0x2u) ? SPI_CPOL_1 : SPI_CPOL_0;
	const spi_cpha_t cpha = (mode & 0x1u) ? SPI_CPHA_1 : SPI_CPHA_0;

	spi_flash_cs_high();
	spi_set_format(SPI_INST, 8, cpol, cpha, SPI_MSB_FIRST);
	uint32_t actual = spi_set_baudrate(SPI_INST, speed_hz);
	return actual;
}

void spi_flash_cs_low(void) {
	gpio_put(PIN_SPI_CS_N, 0);
}

void spi_flash_cs_high(void) {
	while (spi_is_busy(SPI_INST)) {
		tight_loop_contents();
	}
	gpio_put(PIN_SPI_CS_N, 1);
}

void spi_flash_write(const uint8_t *data, size_t len) {
	if (len == 0) {
		return;
	}
	spi_write_blocking(SPI_INST, data, len);
}

void spi_flash_read(uint8_t repeated_tx, uint8_t *data, size_t len) {
	if (len == 0) {
		return;
	}
	spi_read_blocking(SPI_INST, repeated_tx, data, len);
}

void spi_flash_read_dma_start(uint8_t *dst, size_t len) {
	while (spi_is_readable(SPI_INST)) {
		(void)spi_get_hw(SPI_INST)->dr;
	}
	spi_get_hw(SPI_INST)->icr = SPI_SSPICR_RORIC_BITS;

	dma_channel_config rx_cfg = dma_channel_get_default_config((uint)dma_rx_ch);
	channel_config_set_transfer_data_size(&rx_cfg, DMA_SIZE_8);
	channel_config_set_read_increment(&rx_cfg, false);
	channel_config_set_write_increment(&rx_cfg, true);
	channel_config_set_dreq(&rx_cfg, DREQ_SPI0_RX);
	dma_channel_configure((uint)dma_rx_ch, &rx_cfg, dst, &spi_get_hw(SPI_INST)->dr,
			      (uint32_t)len, false);

	dma_channel_config tx_cfg = dma_channel_get_default_config((uint)dma_tx_ch);
	channel_config_set_transfer_data_size(&tx_cfg, DMA_SIZE_8);
	channel_config_set_read_increment(&tx_cfg, true);
	channel_config_set_write_increment(&tx_cfg, false);
	channel_config_set_dreq(&tx_cfg, DREQ_SPI0_TX);
	dma_channel_configure((uint)dma_tx_ch, &tx_cfg, &spi_get_hw(SPI_INST)->dr,
			      dma_ff_buf, (uint32_t)len, false);

	dma_channel_start((uint)dma_rx_ch);
	dma_channel_start((uint)dma_tx_ch);
}

bool spi_flash_read_dma_busy(void) {
	return dma_channel_is_busy((uint)dma_rx_ch);
}

void spi_flash_read_status(uint8_t *status) {
	static const uint8_t cmd = 0x05;
	spi_flash_cs_low();
	spi_flash_write(&cmd, 1);
	spi_flash_read(0xFF, status, 1);
	spi_flash_cs_high();
}

int spi_flash_wait_wip(uint32_t timeout_ms, uint8_t *last_status) {
	absolute_time_t deadline = make_timeout_time_ms(timeout_ms);
	uint8_t status = 0;

	for (;;) {
		spi_flash_read_status(&status);
		if (last_status != NULL) {
			*last_status = status;
		}
		if ((status & 0x01u) == 0u) {
			return 0;
		}
		if (time_reached(deadline)) {
			return -1;
		}
		tud_task();
		sleep_us(50);
	}
}

void spi_flash_abort(void) {
	while (spi_is_busy(SPI_INST)) {
		tight_loop_contents();
	}
	gpio_put(PIN_SPI_CS_N, 1);
	while (spi_is_readable(SPI_INST)) {
		(void)spi_get_hw(SPI_INST)->dr;
	}
	spi_get_hw(SPI_INST)->icr = SPI_SSPICR_RORIC_BITS;
}
