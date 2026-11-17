/*
 * mcp41100_driver.c
 *
 *  Created on: Jun 15, 2026
 *      Author: andrey
 */

#include "drivers/mcp41100_driver.h"
#include "main.h"
#include "drivers/spi_bus.h"
#include <stdint.h>
#include <string.h>

#define MCP41100_SPI_TIMEOUT_MS          10U
#define MCP41100_COMMAND_WRITE_WIPER0    0x11U
#define MCP41100_NO_SPI_STATUS           UINT32_MAX

/*
 * MCP41100 write command:
 * command byte = X X C1 C0 X X P1 P0
 *
 * For "write data" C1:C0 = 0:1.
 * For MCP41XXX single potentiometer, P1 is don't-care, P0 selects pot 0.
 * We use 0001 0001b = 0x11.
 */
static const SpiBusDevice_t g_mcp41100_spi_devices[MCP41100_DEVICE_COUNT] = {
	[MCP41100_DEVICE_0] = SPI_BUS_DEVICE_MCP_0,
	[MCP41100_DEVICE_1] = SPI_BUS_DEVICE_MCP_1,
	[MCP41100_DEVICE_2] = SPI_BUS_DEVICE_MCP_2,
	[MCP41100_DEVICE_3] = SPI_BUS_DEVICE_MCP_3,
	[MCP41100_DEVICE_4] = SPI_BUS_DEVICE_MCP_4,
	[MCP41100_DEVICE_5] = SPI_BUS_DEVICE_MCP_5,
	[MCP41100_DEVICE_6] = SPI_BUS_DEVICE_MCP_6,
	[MCP41100_DEVICE_7] = SPI_BUS_DEVICE_MCP_7,
};

/*
 * MCP41100 driver diagnostic counters.
 *
 * These counters are firmware-local until a future read-only F020/F021
 * diagnostic block explicitly advertises them. They are not part of F007
 * GET_STATUS and do not prove hardware-confirmed wiper position.
 */
static volatile Mcp41100Diagnostics_t g_mcp41100_diag;

/*
 * Record MCP41100 operation status.
 *
 * last_status is the driver-level result returned to the caller.
 * last_spi_status preserves the lower-level SPI bus result when an SPI
 * transaction was attempted. If SPI was not touched, MCP41100_NO_SPI_STATUS
 * is stored instead.
 */
static void Mcp41100_RecordStatus(Mcp41100Status_t status,
		uint32_t spi_status)
{
	g_mcp41100_diag.last_status = (uint32_t)status;
	g_mcp41100_diag.last_spi_status = spi_status;

	switch (status) {
	case MCP41100_FRAME_SENT:
		g_mcp41100_diag.frame_sent_count++;
		break;

	case MCP41100_INVALID_DEVICE:
		g_mcp41100_diag.invalid_device_count++;
		break;

	case MCP41100_INVALID_ARG:
		g_mcp41100_diag.invalid_arg_count++;
		break;

	case MCP41100_TRANSPORT_ERROR:
		g_mcp41100_diag.transport_error_count++;
		break;

	default:
		break;
	}
}

Mcp41100Status_t Mcp41100_WriteWiper(Mcp41100Device_t device,
		uint8_t wiper_code)
{
	uint8_t tx_frame[2];
	SpiBusStatus_t spi_status;

	g_mcp41100_diag.write_request_count++;

	if ((uint32_t)device >= (uint32_t)MCP41100_DEVICE_COUNT) {
		Mcp41100_RecordStatus(MCP41100_INVALID_DEVICE,
				MCP41100_NO_SPI_STATUS);
		return MCP41100_INVALID_DEVICE;
	}

	g_mcp41100_diag.last_device = (uint32_t)device;
	g_mcp41100_diag.last_wiper_code = (uint32_t)wiper_code;

	tx_frame[0] = MCP41100_COMMAND_WRITE_WIPER0;
	tx_frame[1] = wiper_code;

	spi_status = SpiBus_Transmit(g_mcp41100_spi_devices[device],
			tx_frame,
			(uint16_t)sizeof(tx_frame),
			MCP41100_SPI_TIMEOUT_MS);

	if (spi_status != SPI_BUS_OK) {
		Mcp41100_RecordStatus(MCP41100_TRANSPORT_ERROR,
				(uint32_t)spi_status);
		return MCP41100_TRANSPORT_ERROR;
	}

	/*
	 * Count a write frame transmitted by STM32 without SPI transport failure.
	 * This is not a hardware readback confirmation from the MCP41100.
	 */
	Mcp41100_RecordStatus(MCP41100_FRAME_SENT, (uint32_t)spi_status);
	return MCP41100_FRAME_SENT;
}

/*
 * Copy MCP41100 diagnostics into caller-provided storage.
 *
 * No protocol command currently calls this API. Future F020/F021 diagnostics
 * may use it only through advertised read-only engineering blocks.
 */
void Mcp41100_GetDiagnostics(Mcp41100Diagnostics_t *out)
{
	uint32_t primask;

	if (out == NULL) {
		Mcp41100_RecordStatus(MCP41100_INVALID_ARG,
				MCP41100_NO_SPI_STATUS);
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	memcpy(out, (const void *)&g_mcp41100_diag, sizeof(*out));

	__set_PRIMASK(primask);
}
