/*
 * mcp41100_driver.h
 *
 *  Created on: Jun 15, 2026
 *      Author: andrey
 */

#ifndef INC_MCP41100_DRIVER_H_
#define INC_MCP41100_DRIVER_H_

#include <stdint.h>

#define MCP41100_WIPER_MID_SCALE_CODE     0x80U

/*
 * Logical MCP41100 devices on the photometer board.
 *
 * This enum describes physical MCP chips, not wavelength meaning.
 * Wavelength/channel policy stays in the photometer domain layer.
 */
typedef enum {
	MCP41100_DEVICE_0 = 0,
	MCP41100_DEVICE_1,
	MCP41100_DEVICE_2,
	MCP41100_DEVICE_3,
	MCP41100_DEVICE_4,
	MCP41100_DEVICE_5,
	MCP41100_DEVICE_6,
	MCP41100_DEVICE_7,
	MCP41100_DEVICE_COUNT
} Mcp41100Device_t;

/*
 * Driver-level status for MCP41100 operations.
 *
 * The driver maps lower-level SpiBusStatus_t values into MCP41100-specific
 * statuses. Upper layers must not depend on HAL or raw SPI bus internals.
 */
typedef enum {
	MCP41100_OK = 0,
	MCP41100_INVALID_DEVICE,
	MCP41100_INVALID_ARG,
	MCP41100_SPI_INVALID_DEVICE,
	MCP41100_SPI_INVALID_ARG,
	MCP41100_SPI_MUTEX_TIMEOUT,
	MCP41100_SPI_ISR_CONTEXT,
	MCP41100_SPI_TIMEOUT,
	MCP41100_SPI_HAL_ERROR,
	MCP41100_INTERNAL_ERROR,
} Mcp41100Status_t;


/*
 * MCP41100 driver diagnostics.
 *
 * Shadowed write counts are firmware-side facts only. MCP41100 in this
 * topology has no readback path, so these counters must not be interpreted
 * as hardware-confirmed wiper state.
 */
typedef struct {
	uint32_t write_count;
	uint32_t invalid_device_count;
	uint32_t invalid_arg_count;
	uint32_t spi_invalid_device_count;
	uint32_t spi_invalid_arg_count;
	uint32_t spi_mutex_timeout_count;
	uint32_t spi_isr_context_count;
	uint32_t spi_timeout_count;
	uint32_t spi_hal_error_count;
	uint32_t internal_error_count;
	uint32_t last_status;
	uint32_t last_spi_status;
} Mcp41100Diagnostics_t;

/*
 * Write one 8-bit wiper code to one MCP41100 device.
 *
 * This only applies the code passed by the caller. It does not choose gain,
 * run calibration, or interpret photometer wavelength semantics.
 */
Mcp41100Status_t Mcp41100_WriteWiper(Mcp41100Device_t device,
		uint8_t wiper_code);

/*
 * Copy current driver diagnostics into caller-provided storage.
 *
 * If out is NULL, the driver records an invalid argument event and returns.
 */
void Mcp41100_GetDiagnostics(Mcp41100Diagnostics_t *out);

#endif /* INC_MCP41100_DRIVER_H_ */
