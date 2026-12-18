/*
 * ads8688_driver.c
 *
 *  Created on: Jun 16, 2026
 *      Author: andrey
 */

#include "drivers/ads8688_driver.h"
#include "main.h"
#include "drivers/spi_bus.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define ADS8688_NO_SPI_STATUS        UINT32_MAX
#define ADS8688_NO_COMMAND           0x00000000UL
#define ADS8688_FRAME_BYTE_COUNT     4U
#define ADS8688_DUMMY_BYTE           0x00U
#define ADS8688_RESULT_SHIFT         0U
#define ADS8688_RESULT_MASK          0x0000FFFFUL
#define ADS8688_DEFAULT_SDO_UPPER    0xFFFF0000UL
#define ADS8688_PROGRAM_REGISTER_BASE 0x05U
#define ADS8688_PROGRAM_WRITE_BIT     0x01U
#define ADS8688_PROGRAM_FRAME_BYTES   3U

/*
 * ADS8688 manual channel select command words.
 *
 * These values come from the ADS8688 command register map. The software
 * readout path uses them for manual channel selection; SPI timing and real
 * ADC response still require bench validation.
 */
static const uint16_t s_ads8688_manual_channel_command[ADS8688_CHANNEL_COUNT] = {
		0xC000U,
		0xC400U,
		0xC800U,
		0xCC00U,
		0xD000U,
		0xD400U,
		0xD800U,
		0xDC00U
};

/*
 * ADS8688 driver diagnostics.
 *
 * These counters belong to the ADC boundary driver only. Photometer domain
 * status and wavelength masks are handled above this layer. They remain
 * firmware-local until a future read-only F020/F021 diagnostic block explicitly
 * advertises them; they are not part of F007 GET_STATUS and do not prove
 * physical ADS8688 hardware validation.
 */
static volatile Ads8688Diagnostics_t g_ads8688_diag;

/*
 * Record ADS8688 operation status and grouped diagnostic counters.
 */
static void Ads8688_RecordStatus(Ads8688Status_t status, uint32_t spi_status)
{
	g_ads8688_diag.last_status = (uint32_t)status;
	g_ads8688_diag.last_spi_status = spi_status;

	switch (status) {
	case ADS8688_INVALID_CHANNEL:
		g_ads8688_diag.invalid_channel_count++;
		break;

	case ADS8688_INVALID_ARG:
		g_ads8688_diag.invalid_arg_count++;
		break;

	/*
	 * Record SPI transport failure as one ADS8688 driver-level error.
	 *
	 * The raw SpiBusStatus_t value is preserved only in last_spi_status for
	 * diagnostics. The public ADS8688 status does not mirror SPI bus statuses.
	 */
	case ADS8688_TRANSPORT_ERROR:
		g_ads8688_diag.transport_error_count++;
		break;

	/*
	 * Hardware-validation note:
	 *
	 * This status is recorded when the received SDO frame does not match the
	 * implemented default-format software checks. SPI phase and MISO timing must
	 * still be verified on hardware with a logic analyzer.
	 */
	case ADS8688_PROTOCOL_ERROR:
		g_ads8688_diag.protocol_error_count++;
		break;

	case ADS8688_OK:
		break;

	default:
		break;
	}
}

/*
 * Build one 32-SCLK ADS8688 manual-channel data frame.
 *
 * The ADS8688 reads the 16-bit command during the first 16 SCLK cycles. The
 * remaining 16 clocks are dummy clocks used to receive SDO data.
 */
static void Ads8688_BuildManualFrame(uint16_t command,
		uint8_t frame[ADS8688_FRAME_BYTE_COUNT])
{
	frame[0] = (uint8_t)(command >> 8);
	frame[1] = (uint8_t)(command & 0x00FFU);
	frame[2] = ADS8688_DUMMY_BYTE;
	frame[3] = ADS8688_DUMMY_BYTE;
}

/*
 * Compose the received 32-bit SDO stream in MSB-first order.
 */
static uint32_t Ads8688_ComposeResponseFrame(
		const uint8_t frame[ADS8688_FRAME_BYTE_COUNT])
{
	return (((uint32_t)frame[0]) << 24)
			| (((uint32_t)frame[1]) << 16)
			| (((uint32_t)frame[2]) << 8)
			| ((uint32_t)frame[3]);
}

/*
 * Extract the 16-bit conversion result from default SDO format.
 *
 * Bench validation with SPI mode 1 shows the ADS8688 32-bit capture as
 * 16 leading zero bits followed by the conversion result in bits 15..0.
 */
static uint16_t Ads8688_ExtractRaw(uint32_t response_frame)
{
	return (uint16_t)((response_frame >> ADS8688_RESULT_SHIFT)
			& ADS8688_RESULT_MASK);
}

/*
 * Validate software assumptions for the default SDO format.
 *
 * The default SDO[2:0] format transmits 16 leading zero bits followed by
 * the 16-bit conversion result. The upper half must therefore be zero.
 * The previous low-9-bits check based on datasheet Table 14 rejected the
 * valid bench frame 0x00008008 and produced a false protocol error.
 */
static bool Ads8688_IsDefaultSdoFrame(uint32_t response_frame)
{
	return ((response_frame & ADS8688_DEFAULT_SDO_UPPER) == 0UL);
}

/*
 * Write one ADS8688 program register.
 *
 * The 24-SCLK frame carries a 7-bit register address in bits 15..9, a write
 * flag in bit 8 and the data byte in bits 7..0. The final 8 clocks return the
 * written byte on SDO. The readback is intentionally not parsed here because
 * the manual-channel parser is specific to conversion frames.
 */
static Ads8688Status_t Ads8688_WriteProgramRegister(uint8_t address,
		uint8_t data)
{
	uint8_t tx_frame[ADS8688_PROGRAM_FRAME_BYTES];
	uint8_t rx_frame[ADS8688_PROGRAM_FRAME_BYTES];
	SpiBusStatus_t spi_status;

	tx_frame[0] = (uint8_t)((address << 1) | ADS8688_PROGRAM_WRITE_BIT);
	tx_frame[1] = data;
	tx_frame[2] = ADS8688_DUMMY_BYTE;

	spi_status = SpiBus_TransmitReceive(SPI_BUS_DEVICE_ADC,
			tx_frame,
			rx_frame,
			(uint16_t)ADS8688_PROGRAM_FRAME_BYTES,
			ADS8688_SPI_TIMEOUT_MS);

	if (spi_status != SPI_BUS_OK) {
		Ads8688_RecordStatus(ADS8688_TRANSPORT_ERROR,
				(uint32_t)spi_status);
		return ADS8688_TRANSPORT_ERROR;
	}

	Ads8688_RecordStatus(ADS8688_OK, (uint32_t)spi_status);
	return ADS8688_OK;
}

/*
 * Configure the same input range on all eight ADS8688 channels.
 *
 * Only range codes documented in datasheet Table 3 are accepted. A partial
 * failure is reported to the caller; the photometer startup path treats it as
 * an ADC fault and blocks SCAN until the next reset.
 */
Ads8688Status_t Ads8688_SetRangeAll(uint8_t range_code)
{
	Ads8688Status_t status;
	uint8_t channel;

	switch (range_code) {
	case 0x00U: /* +/-2.5 x VREF, +/-10.24 V */
	case 0x01U: /* +/-1.25 x VREF, +/-5.12 V */
	case 0x02U: /* +/-0.625 x VREF, +/-2.56 V */
	case 0x05U: /* 0 .. 2.5 x VREF, 0..10.24 V */
	case 0x06U: /* 0 .. 1.25 x VREF, 0..5.12 V */
		break;

	default:
		Ads8688_RecordStatus(ADS8688_INVALID_ARG, ADS8688_NO_SPI_STATUS);
		return ADS8688_INVALID_ARG;
	}

	for (channel = 0U; channel < ADS8688_CHANNEL_COUNT; channel++) {
		status = Ads8688_WriteProgramRegister(
				(uint8_t)(ADS8688_PROGRAM_REGISTER_BASE + channel),
				range_code);
		if (status != ADS8688_OK) {
			return status;
		}
	}

	return ADS8688_OK;
}

/*
 * Copy ADS8688 diagnostics using a short critical section.
 *
 * No protocol command currently calls this API. Future F020/F021 diagnostics
 * may use it only through advertised read-only engineering blocks.
 */
void Ads8688_GetDiagnostics(Ads8688Diagnostics_t *out)
{
	uint32_t primask;

	if (out == NULL) {
		Ads8688_RecordStatus(ADS8688_INVALID_ARG, ADS8688_NO_SPI_STATUS);
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	memcpy(out, (const void *)&g_ads8688_diag, sizeof(*out));

	__set_PRIMASK(primask);
}

/*
 * Read one ADC channel through the ADS8688 manual-channel sequence.
 *
 * The two-frame command/response flow follows the ADS8688 datasheet:
 * first frame selects MAN_Ch_n and discards the previous conversion result,
 * second frame reads the conversion result for the selected channel.
 *
 * Hardware validation is still required for SPI mode, SCLK/MISO timing,
 * frame alignment and analog raw-value plausibility.
 */
Ads8688Status_t Ads8688_ReadChannel(Ads8688Channel_t channel, uint16_t *raw)
{
	uint8_t tx_frame[ADS8688_FRAME_BYTE_COUNT];
	uint8_t rx_discard_frame[ADS8688_FRAME_BYTE_COUNT];
	uint8_t rx_data_frame[ADS8688_FRAME_BYTE_COUNT];
	uint32_t response_frame;
	uint16_t raw_value;
	uint32_t command;
	SpiBusStatus_t spi_status;

	/*
	 * Validate caller storage before touching the output pointer.
	 */
	if (raw == NULL) {
		Ads8688_RecordStatus(ADS8688_INVALID_ARG, ADS8688_NO_SPI_STATUS);
		return ADS8688_INVALID_ARG;
	}

	/*
	 * Reject values outside the physical ADS8688 channel range.
	 */
	if ((uint32_t)channel >= ADS8688_CHANNEL_COUNT) {
		g_ads8688_diag.last_channel = (uint32_t)channel;
		g_ads8688_diag.last_command = ADS8688_NO_COMMAND;
		g_ads8688_diag.last_response_frame = 0UL;
		g_ads8688_diag.last_raw = 0U;

		Ads8688_RecordStatus(ADS8688_INVALID_CHANNEL, ADS8688_NO_SPI_STATUS);
		return ADS8688_INVALID_CHANNEL;
	}

	command = (uint32_t)s_ads8688_manual_channel_command[(uint32_t)channel];

	/*
	 * Keep a deterministic caller-visible value until a valid response is parsed.
	 */
	*raw = 0U;

	/*
	 * Select the requested manual channel.
	 *
	 * The ADS8688 converts the channel selected in the previous frame. Therefore
	 * this first 32-SCLK frame programs MAN_Ch_n and discards the previous
	 * conversion result.
	 */
	Ads8688_BuildManualFrame((uint16_t)command, tx_frame);

	g_ads8688_diag.last_channel = (uint32_t)channel;
	g_ads8688_diag.last_command = command;
	g_ads8688_diag.last_response_frame = 0UL;
	g_ads8688_diag.last_raw = 0U;

	spi_status = SpiBus_TransmitReceive(SPI_BUS_DEVICE_ADC,
			tx_frame,
			rx_discard_frame,
			(uint16_t)ADS8688_FRAME_BYTE_COUNT,
			ADS8688_SPI_TIMEOUT_MS);

	if (spi_status != SPI_BUS_OK) {
		Ads8688_RecordStatus(ADS8688_TRANSPORT_ERROR,
				(uint32_t)spi_status);
		return ADS8688_TRANSPORT_ERROR;
	}

	/*
	 * Read the selected channel in the second frame.
	 *
	 * Sending MAN_Ch_n again keeps the device in the same manual-channel mode
	 * and provides the conversion result for the channel selected above.
	 */
	spi_status = SpiBus_TransmitReceive(SPI_BUS_DEVICE_ADC,
			tx_frame,
			rx_data_frame,
			(uint16_t)ADS8688_FRAME_BYTE_COUNT,
			ADS8688_SPI_TIMEOUT_MS);

	if (spi_status != SPI_BUS_OK) {
		Ads8688_RecordStatus(ADS8688_TRANSPORT_ERROR,
				(uint32_t)spi_status);
		return ADS8688_TRANSPORT_ERROR;
	}

	/*
	 * Parse and check the ADS8688 data frame.
	 *
	 * The 32-SCLK capture in SPI mode 1 carries 16 leading zero bits followed
	 * by the 16-bit conversion result, so the upper half must be zero.
	 */
	response_frame = Ads8688_ComposeResponseFrame(rx_data_frame);
	raw_value = Ads8688_ExtractRaw(response_frame);
	g_ads8688_diag.last_response_frame = response_frame;
	g_ads8688_diag.last_raw = (uint32_t)raw_value;

	if (!Ads8688_IsDefaultSdoFrame(response_frame)) {
		Ads8688_RecordStatus(ADS8688_PROTOCOL_ERROR, (uint32_t)spi_status);
		return ADS8688_PROTOCOL_ERROR;
	}

	*raw = raw_value;
	g_ads8688_diag.read_count++;

	/*
	 * ADS8688_OK means the implemented software checks passed. It does not mark
	 * the readout path as production-accepted until hardware validation is done.
	 */
	Ads8688_RecordStatus(ADS8688_OK, (uint32_t)spi_status);
	return ADS8688_OK;
}
