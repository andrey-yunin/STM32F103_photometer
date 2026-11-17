/*
 * spi_bus.h
 *
 *  Created on: Jun 11, 2026
 *      Author: andrey
 */

#ifndef INC_SPI_BUS_H_
#define INC_SPI_BUS_H_

#include <stdint.h>

/*
 * Logical devices on the shared SPI1 bus.
 * This layer maps devices only to chip-select lines.
 * Wavelength meaning stays in photometer domain code.
 */
typedef enum {
	SPI_BUS_DEVICE_MCP_0 = 0,
	SPI_BUS_DEVICE_MCP_1,
	SPI_BUS_DEVICE_MCP_2,
	SPI_BUS_DEVICE_MCP_3,
	SPI_BUS_DEVICE_MCP_4,
	SPI_BUS_DEVICE_MCP_5,
	SPI_BUS_DEVICE_MCP_6,
	SPI_BUS_DEVICE_MCP_7,
	SPI_BUS_DEVICE_ADC,
	SPI_BUS_DEVICE_COUNT
} SpiBusDevice_t;

/*
 * SPI bus infrastructure status.
 * Protocol-level ADS8688/MCP errors must be reported by device drivers,
 * not by this shared bus layer.
 */
typedef enum {
	SPI_BUS_OK = 0,
	SPI_BUS_INVALID_DEVICE,
	SPI_BUS_INVALID_ARG,
	SPI_BUS_MUTEX_TIMEOUT,
	SPI_BUS_ISR_CONTEXT,
	SPI_BUS_HAL_TIMEOUT,
	SPI_BUS_HAL_ERROR
} SpiBusStatus_t;

/*
 * Driver-local counters reserved for bench support and future read-only
 * engineering diagnostics. They are not protocol-visible today and must not be
 * exposed as common F007 metrics.
 */
typedef struct {
	uint32_t tx_count;
	uint32_t txrx_count;
	uint32_t mutex_timeout_count;
	uint32_t isr_reject_count;
	uint32_t invalid_device_count;
	uint32_t invalid_arg_count;
	uint32_t hal_timeout_count;
	uint32_t hal_error_count;
	uint32_t last_hal_error;
	uint32_t last_status;
} SpiBusDiagnostics_t;

/*
 * Force all active-low chip-select lines to idle HIGH.
 */
void SpiBus_DeassertAllCs(void);

/*
 * Blocking transmit transaction protected by spi_mutex.
 */
SpiBusStatus_t SpiBus_Transmit(SpiBusDevice_t device,
		const uint8_t *tx_data,
		uint16_t len,
		uint32_t timeout_ms);

/*
 * Blocking transmit/receive transaction protected by spi_mutex.
 */
SpiBusStatus_t SpiBus_TransmitReceive(SpiBusDevice_t device,
		const uint8_t *tx_data,
		uint8_t *rx_data,
		uint16_t len,
		uint32_t timeout_ms);

/*
 * Copy SPI bus diagnostics into caller-provided storage.
 *
 * No protocol command currently calls this API. Future F020/F021 diagnostics
 * may use it only through advertised read-only engineering blocks.
 */
void SpiBus_GetDiagnostics(SpiBusDiagnostics_t *out);

#endif /* INC_SPI_BUS_H_ */
