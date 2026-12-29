#ifndef PICO_SPI_FLASH_H
#define PICO_SPI_FLASH_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define PIN_SPI_CS_N 1u
#define PIN_SPI_SCK 2u
#define PIN_SPI_TX 3u
#define PIN_SPI_RX 4u

#define SPI_FLASH_DMA_CHUNK 4096u

void spi_flash_init(void);
uint32_t spi_flash_set_config(uint32_t speed_hz, uint8_t mode);
void spi_flash_cs_low(void);
void spi_flash_cs_high(void);
void spi_flash_write(const uint8_t *data, size_t len);
void spi_flash_read(uint8_t repeated_tx, uint8_t *data, size_t len);
void spi_flash_read_dma_start(uint8_t *dst, size_t len);
bool spi_flash_read_dma_busy(void);
void spi_flash_read_status(uint8_t *status);
int spi_flash_wait_wip(uint32_t timeout_ms, uint8_t *last_status);
void spi_flash_abort(void);

#endif /* PICO_SPI_FLASH_H */
