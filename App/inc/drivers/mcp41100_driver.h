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
 * Driver-level status for MCP41100 write-frame operations.
 *
 * MCP41100_FRAME_SENT means the STM32 transmitted the write frame without a
 * transport failure. The MCP41100 has no readback path in this topology, so
 * this status does not confirm physical wiper position or analog gain.
 */
typedef enum {
	MCP41100_FRAME_SENT = 0,
	MCP41100_INVALID_DEVICE,
	MCP41100_INVALID_ARG,
	MCP41100_TRANSPORT_ERROR,
} Mcp41100Status_t;

/*
 * MCP41100 driver diagnostics.
 *
 * Driver-local counters reserved for bench support and future read-only
 * engineering diagnostics. They are not protocol-visible today and are not
 * common F007 metrics. Shadowed write counts are firmware-side facts only:
 * MCP41100 in this topology has no readback path, so these counters must not
 * be interpreted as hardware-confirmed wiper state.
 */
typedef struct {
	uint32_t write_request_count;
	uint32_t frame_sent_count;
	uint32_t invalid_device_count;
	uint32_t invalid_arg_count;
	uint32_t transport_error_count;
	uint32_t last_status;
	uint32_t last_spi_status;
	uint32_t last_device;
	uint32_t last_wiper_code;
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
 * No protocol command currently calls this API. Future F020/F021 diagnostics
 * may use it only through advertised read-only engineering blocks. If out is
 * NULL, the driver records an invalid argument event and returns.
 */
void Mcp41100_GetDiagnostics(Mcp41100Diagnostics_t *out);

#endif /* INC_MCP41100_DRIVER_H_ */
