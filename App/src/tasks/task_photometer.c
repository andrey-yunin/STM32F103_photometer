/*
 * task_photometer.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_photometer.h"

#include "app_config.h"
#include "app_queues.h"
#include "can_protocol.h"
#include "cmsis_os.h"
#include "mcp41100_driver.h"
#include "ads8688_driver.h"
#include "tasks/task_watchdog.h"

#include <string.h>

#define PHOTOMETER_MCP_SETTLE_MS             2U
#define PHOTOMETER_OPTICAL_SETTLE_MS         10U

#define PHOTOMETER_ADC_LOW_FAULT_RAW         2048U
#define PHOTOMETER_ADC_LOW_WARN_RAW          8192U
#define PHOTOMETER_ADC_HIGH_WARN_RAW         57343U
#define PHOTOMETER_ADC_HIGH_FAULT_RAW        63487U

#define PHOTOMETER_ADS_STARTUP_READY_DELAY_MS  20U

/*
 * Photometer controller runtime state.
 *
 * Owner: task_photometer only. Dispatcher does not write this state; it only
 * queues PhotometerCommand_t. MCP/ADC/GPIO drivers do not know about this
 * state.
 *
 * A read-only copy may be exposed later through advertised F020/F021
 * engineering diagnostic blocks, but this structure itself is not protocol
 * visible and must not be routed into F007 GET_STATUS.
 */
typedef struct {
	bool busy;
	uint16_t active_cmd_code;

	uint8_t state;
	uint8_t last_scan_status;
	uint8_t last_calibration_status;
	uint16_t last_executor_nack;

	uint8_t supported_wavelength_mask;
	uint8_t calibration_valid_mask;
	uint8_t calibration_recommended_mask;
	uint8_t calibration_required_mask;
	uint8_t calibration_failed_mask;

	uint8_t adc_underflow_mask;
	uint8_t adc_overflow_mask;
	uint8_t gain_limit_mask;
	uint8_t mcp_error_mask;
	uint8_t adc_error_mask;

	uint8_t gain_code[PHOTOMETER_CHANNEL_COUNT];
	uint16_t last_adc_raw[PHOTOMETER_CHANNEL_COUNT];

	uint32_t scan_count;
	uint32_t calibration_count;
	uint32_t calibration_fail_count;
} PhotometerRuntimeState_t;

static PhotometerRuntimeState_t s_photometer;

/*
 * Copy photometer runtime state for future read-only engineering diagnostics.
 *
 * No protocol command currently calls this API, and no
 * CAN_DIAG_BLOCK_PHOTOMETER_* selector is advertised today. The API is kept as
 * an internal snapshot boundary so future F020/F021 diagnostics can read
 * task-owned state without exposing write access. It must not be routed into
 * the common F007 GET_STATUS metrics.
 */
void Photometer_GetStatusSnapshot(PhotometerStatusSnapshot_t *out)
{
	uint32_t primask;

	if (out == NULL) {
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	out->state = s_photometer.state;
	out->last_scan_status = s_photometer.last_scan_status;
	out->last_calibration_status = s_photometer.last_calibration_status;
	out->last_executor_nack = s_photometer.last_executor_nack;

	out->supported_wavelength_mask = s_photometer.supported_wavelength_mask;
	out->calibration_valid_mask = s_photometer.calibration_valid_mask;
	out->calibration_recommended_mask = s_photometer.calibration_recommended_mask;
	out->calibration_required_mask = s_photometer.calibration_required_mask;
	out->calibration_failed_mask = s_photometer.calibration_failed_mask;

	out->adc_underflow_mask = s_photometer.adc_underflow_mask;
	out->adc_overflow_mask = s_photometer.adc_overflow_mask;
	out->gain_limit_mask = s_photometer.gain_limit_mask;
	out->mcp_error_mask = s_photometer.mcp_error_mask;
	out->adc_error_mask = s_photometer.adc_error_mask;

	for (uint8_t i = 0; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		out->gain_code[i] = s_photometer.gain_code[i];
		out->last_adc_raw[i] = s_photometer.last_adc_raw[i];
	}

	out->scan_count = s_photometer.scan_count;
	out->calibration_count = s_photometer.calibration_count;
	out->calibration_fail_count = s_photometer.calibration_fail_count;

	__set_PRIMASK(primask);
}

static void Photometer_InitRuntimeState(void)
{
	memset(&s_photometer, 0, sizeof(s_photometer));

	s_photometer.busy = false;
	s_photometer.active_cmd_code = 0U;
	s_photometer.state = CAN_PHOTOMETER_STATE_NEED_CALIBRATION;

	s_photometer.last_scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	s_photometer.last_calibration_status = CAN_PHOTOMETER_CAL_STATUS_REQUIRED;
	s_photometer.last_executor_nack = CAN_ERR_NONE;

	s_photometer.supported_wavelength_mask = CAN_PHOTOMETER_WL_ALL_MASK;
	s_photometer.calibration_required_mask = CAN_PHOTOMETER_WL_ALL_MASK;

	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		s_photometer.gain_code[i] = MCP41100_WIPER_MID_SCALE_CODE;
	}
}

static const uint16_t s_wavelength_nm[PHOTOMETER_CHANNEL_COUNT] = {
	340U,
	405U,
	450U,
	510U,
	546U,
	578U,
	630U,
	670U
};

/*
 * DATA sequence follows the common executor DATA format:
 * bit7 marks EOT, bits 6..0 carry the frame index.
 */
static uint8_t Photometer_MakeSequence(uint8_t index, bool is_last)
{
	uint8_t sequence = (uint8_t)(index & CAN_DATA_SEQ_INDEX_MASK);
	if (is_last) {
		sequence |= CAN_DATA_SEQ_EOT_MASK;
	}
	return sequence;
}

static void Photometer_WriteLe16(uint8_t *data, uint16_t value)
{
	data[0] = (uint8_t)(value & 0xFFU);
	data[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void Photometer_HandleGetWavelengths(const PhotometerCommand_t *command)
{
	uint16_t wavelengths[PHOTOMETER_CHANNEL_COUNT];
	uint8_t count = 0U;

	/*
	 * Low-level 0x0403 returns supported wavelength values in canonical channel
	 * order. Conductor converts this into the Host-level count + UINT16[] model.
	 */
	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		if ((s_photometer.supported_wavelength_mask & (1U << i)) != 0U) {
			wavelengths[count++] = s_wavelength_nm[i];
		}
	}

	/*
	 * DATA payload has 6 command-defined bytes, so one frame carries up to
	 * three UINT16 wavelength values.
	 */
	for (uint8_t sent = 0U, seq = 0U; sent < count; seq++) {
		uint8_t data[CAN_DATA_PAYLOAD_MAX] = {0};
		uint8_t values_in_frame = 0U;

		while ((values_in_frame < 3U) && (sent < count)) {
			Photometer_WriteLe16(&data[values_in_frame * 2U], wavelengths[sent]);
			values_in_frame++;
			sent++;
		}

		CAN_SendData(command->cmd_code,
				Photometer_MakeSequence(seq, sent >= count),
				data,
				sizeof(data));
	}
	CAN_SendDone(command->cmd_code, command->photometer_id);
}

/*
 * Domain channel -> physical MCP mapping.
 *
 * The MCP driver deals with physical SPI devices only. Wavelength meaning stays
 * here, in the photometer controller.
 */
static const Mcp41100Device_t s_mcp_by_channel[PHOTOMETER_CHANNEL_COUNT] = {
	MCP41100_DEVICE_0,
	MCP41100_DEVICE_1,
	MCP41100_DEVICE_2,
	MCP41100_DEVICE_3,
	MCP41100_DEVICE_4,
	MCP41100_DEVICE_5,
	MCP41100_DEVICE_6,
	MCP41100_DEVICE_7
};

/*
 * Domain channel -> physical ADS8688 channel mapping.
 *
 * Wavelength meaning stays in the photometer controller. The ADS8688 driver
 * only receives physical ADC channel numbers.
 */
static const Ads8688Channel_t s_ads_by_channel[PHOTOMETER_CHANNEL_COUNT] = {
	ADS8688_CHANNEL_0,
	ADS8688_CHANNEL_1,
	ADS8688_CHANNEL_2,
	ADS8688_CHANNEL_3,
	ADS8688_CHANNEL_4,
	ADS8688_CHANNEL_5,
	ADS8688_CHANNEL_6,
	ADS8688_CHANNEL_7
};

/*
 * Convert device-driver failures into executor-level NACK codes.
 *
 * SPI transport failures are separated from MCP/domain failures so diagnostics
 * can later show whether the fault is bus-level or device/API-level.
 */
static uint16_t Photometer_MapMcpStatusToNack(Mcp41100Status_t status)
{
	switch (status) {
	case MCP41100_FRAME_SENT:
		return CAN_ERR_NONE;

	case MCP41100_TRANSPORT_ERROR:
		return CAN_ERR_PHOT_SPI_ERROR;

	case MCP41100_INVALID_DEVICE:
	case MCP41100_INVALID_ARG:
	default:
		return CAN_ERR_PHOT_MCP_ERROR;
	}
}

static bool Photometer_ApplyGainMask(uint8_t wavelength_mask)
{
	bool success = true;
	uint16_t last_nack = CAN_ERR_NONE;

	/*
	 * Apply the current RAM gain_code[] to every selected wavelength channel.
	 * This is not calibration: it only pushes already selected wiper values to
	 * the MCP41100 devices.
	 */
	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		uint8_t bit = (uint8_t)(1U << i);

		if ((wavelength_mask & bit) == 0U) {
			continue;
		}

		Mcp41100Status_t status =
				Mcp41100_WriteWiper(s_mcp_by_channel[i], s_photometer.gain_code[i]);

		if (status == MCP41100_FRAME_SENT) {
			s_photometer.mcp_error_mask &= (uint8_t)~bit;
			continue;
		}

		success = false;
		s_photometer.mcp_error_mask |= bit;
		last_nack = Photometer_MapMcpStatusToNack(status);
	}

	/*
	 * A partial MCP write failure makes the photometer state untrusted. SCAN and
	 * CALIBRATE must not continue from a state where some gain channels may not
	 * match the controller's RAM model.
	 */
	if (!success) {
		s_photometer.state = CAN_PHOTOMETER_STATE_FAULT;
		s_photometer.last_executor_nack = last_nack;
		s_photometer.last_scan_status = CAN_PHOTOMETER_SCAN_STATUS_MCP_ERROR;
		s_photometer.last_calibration_status = CAN_PHOTOMETER_CAL_STATUS_MCP_ERROR;
	}
	return success;
}

/*
 * Convert ADS8688 driver failures into executor-level NACK codes.
 */
static uint16_t Photometer_MapAdsStatusToNack(Ads8688Status_t status)
{
	switch (status) {
	case ADS8688_OK:
		return CAN_ERR_NONE;

	case ADS8688_TRANSPORT_ERROR:
		return CAN_ERR_PHOT_SPI_ERROR;

	case ADS8688_INVALID_CHANNEL:
	case ADS8688_INVALID_ARG:
	case ADS8688_PROTOCOL_ERROR:
	default:
		return CAN_ERR_PHOT_ADC_ERROR;
	}
}

/*
 * Count selected wavelength channels in canonical channel order.
 */
static uint8_t Photometer_CountSelectedChannels(uint8_t wavelength_mask)
{
	uint8_t count = 0U;

	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		if ((wavelength_mask & (uint8_t)(1U << i)) != 0U) {
			count++;
		}
	}
	return count;
}

/*
 * Finish a failed scan transaction.
 *
 * A scan failure is terminal: after NACK the executor must not send DATA or DONE
 * for the same command transaction.
 */
static void Photometer_FinishScanFailure(const PhotometerCommand_t *command,
		uint8_t scan_status,
		uint16_t nack,
		uint8_t next_state)
{
	s_photometer.busy = false;
	s_photometer.active_cmd_code = 0U;
	s_photometer.state = next_state;
	s_photometer.last_scan_status = scan_status;
	s_photometer.last_executor_nack = nack;

	CAN_SendNack(command->cmd_code, nack);
}

/*
 * Evaluate one ADC raw value against the current bring-up windows.
 *
 * Fault zones invalidate the scan. Warning zones still allow DATA/DONE, but
 * mark the channel as calibration-recommended.
 */
static bool Photometer_EvaluateRaw(uint8_t channel,
		uint16_t raw,
		uint8_t *scan_status,
		uint16_t *nack)
{
	uint8_t bit = (uint8_t)(1U << channel);

	if (raw < PHOTOMETER_ADC_LOW_FAULT_RAW) {
		s_photometer.adc_underflow_mask |= bit;
		s_photometer.adc_overflow_mask &= (uint8_t)~bit;
		s_photometer.calibration_required_mask |= bit;

		*scan_status = CAN_PHOTOMETER_SCAN_STATUS_ADC_UNDER_RANGE;
		*nack = CAN_ERR_PHOT_ADC_UNDER_RANGE;
		return false;
	}

	if (raw > PHOTOMETER_ADC_HIGH_FAULT_RAW) {
		s_photometer.adc_overflow_mask |= bit;
		s_photometer.adc_underflow_mask &= (uint8_t)~bit;
		s_photometer.calibration_required_mask |= bit;

		*scan_status = CAN_PHOTOMETER_SCAN_STATUS_ADC_OVER_RANGE;
		*nack = CAN_ERR_PHOT_ADC_OVER_RANGE;
		return false;
	}

	if (raw <= PHOTOMETER_ADC_LOW_WARN_RAW) {
		s_photometer.adc_underflow_mask |= bit;
		s_photometer.adc_overflow_mask &= (uint8_t)~bit;
		s_photometer.calibration_recommended_mask |= bit;

		if (*scan_status == CAN_PHOTOMETER_SCAN_STATUS_OK) {
			*scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED;
		}

		return true;
	}

	if (raw >= PHOTOMETER_ADC_HIGH_WARN_RAW) {
		s_photometer.adc_overflow_mask |= bit;
		s_photometer.adc_underflow_mask &= (uint8_t)~bit;
		s_photometer.calibration_recommended_mask |= bit;

		if (*scan_status == CAN_PHOTOMETER_SCAN_STATUS_OK) {
			*scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED;
		}

		return true;
	}

	s_photometer.adc_underflow_mask &= (uint8_t)~bit;
	s_photometer.adc_overflow_mask &= (uint8_t)~bit;
	s_photometer.calibration_recommended_mask &= (uint8_t)~bit;

	return true;
}

/*
 * Send scan raw values in the low-level photometer DATA packing.
 *
 * Only requested wavelengths are sent. Values are serialized in canonical
 * wavelength-channel order, up to three UINT16 little-endian values per frame.
 */
static void Photometer_SendScanData(const PhotometerCommand_t *command,
		uint8_t wavelength_mask)
{
	uint8_t total = Photometer_CountSelectedChannels(wavelength_mask);
	uint8_t sent = 0U;
	uint8_t seq = 0U;
	uint8_t channel = 0U;

	while (sent < total) {
		uint8_t data[CAN_DATA_PAYLOAD_MAX] = {0};
		uint8_t values_in_frame = 0U;

		while ((values_in_frame < 3U) &&
				(sent < total) &&
				(channel < PHOTOMETER_CHANNEL_COUNT)) {
			uint8_t bit = (uint8_t)(1U << channel);

			if ((wavelength_mask & bit) != 0U) {
				Photometer_WriteLe16(&data[values_in_frame * 2U],
						s_photometer.last_adc_raw[channel]);
				values_in_frame++;
				sent++;
			}

			channel++;
		}

		CAN_SendData(command->cmd_code,
				Photometer_MakeSequence(seq, sent >= total),
				data,
				sizeof(data));
		seq++;
	}
}

/*
 * Execute one low-level photometer scan.
 *
 * This is production-shaped, but it does not fake success on a no-ADS bench.
 * If the ADS8688 readout is invalid, the transaction ends with NACK and no
 * DATA/DONE frames are emitted.
 */
static void Photometer_HandleScan(const PhotometerCommand_t *command)
{
	uint8_t requested_mask = command->wavelength_mask;
	uint8_t unsupported_mask =
			(uint8_t)(requested_mask & (uint8_t)~s_photometer.supported_wavelength_mask);
	uint8_t scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	uint16_t nack = CAN_ERR_NONE;

	if ((requested_mask == 0U) || (unsupported_mask != 0U)) {
		Photometer_FinishScanFailure(command,
				CAN_PHOTOMETER_SCAN_STATUS_INVALID_WL_MASK,
				CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH,
				s_photometer.state);
		return;
	}

	if (s_photometer.busy) {
		Photometer_FinishScanFailure(command,
				CAN_PHOTOMETER_SCAN_STATUS_BUSY,
				CAN_ERR_DEVICE_BUSY,
				s_photometer.state);
		return;
	}

	if ((s_photometer.state == CAN_PHOTOMETER_STATE_FAULT) ||
			(s_photometer.state == CAN_PHOTOMETER_STATE_SAFE_STATE)) {
		Photometer_FinishScanFailure(command,
				CAN_PHOTOMETER_SCAN_STATUS_NOT_READY,
				CAN_ERR_PHOT_NOT_READY,
				s_photometer.state);
		return;
	}

	s_photometer.busy = true;
	s_photometer.active_cmd_code = command->cmd_code;
	s_photometer.state = CAN_PHOTOMETER_STATE_BUSY_SCAN;
	s_photometer.last_scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	s_photometer.last_executor_nack = CAN_ERR_NONE;

	s_photometer.mcp_error_mask &= (uint8_t)~requested_mask;
	s_photometer.adc_error_mask &= (uint8_t)~requested_mask;

	if (!Photometer_ApplyGainMask(requested_mask)) {
		Photometer_FinishScanFailure(command,
				CAN_PHOTOMETER_SCAN_STATUS_MCP_ERROR,
				s_photometer.last_executor_nack,
				CAN_PHOTOMETER_STATE_FAULT);
		return;
	}

	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

	/*
	 * Allow the digital potentiometer and optical frontend to settle before ADC
	 * readout. These delays are finite and owned by the photometer executor.
	 */
	osDelay(PHOTOMETER_MCP_SETTLE_MS);
	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);
	osDelay(PHOTOMETER_OPTICAL_SETTLE_MS);
	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		uint8_t bit = (uint8_t)(1U << i);
		uint16_t raw = 0U;

		if ((requested_mask & bit) == 0U) {
			continue;
		}

		Ads8688Status_t ads_status =
				Ads8688_ReadChannel(s_ads_by_channel[i], &raw);

		if (ads_status != ADS8688_OK) {
			s_photometer.last_adc_raw[i] = 0U;
			s_photometer.adc_error_mask |= bit;

			Photometer_FinishScanFailure(command,
					CAN_PHOTOMETER_SCAN_STATUS_ADC_ERROR,
					Photometer_MapAdsStatusToNack(ads_status),
					CAN_PHOTOMETER_STATE_FAULT);
			return;
		}

		s_photometer.last_adc_raw[i] = raw;
		s_photometer.adc_error_mask &= (uint8_t)~bit;
		AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

		if (!Photometer_EvaluateRaw(i, raw, &scan_status, &nack)) {
			Photometer_FinishScanFailure(command,
					scan_status,
					nack,
					CAN_PHOTOMETER_STATE_NEED_CALIBRATION);
			return;
		}
	}

	/*
	 * A physically readable raw value is still not a valid scan result if the
	 * requested wavelength calibration is missing or marked required.
	 */
	uint8_t not_valid_mask =
			(uint8_t)(requested_mask & (uint8_t)~s_photometer.calibration_valid_mask);
	uint8_t required_mask =
			(uint8_t)(requested_mask & s_photometer.calibration_required_mask);
	uint8_t missing_calibration_mask = (uint8_t)(not_valid_mask | required_mask);

	if (missing_calibration_mask != 0U) {
		s_photometer.calibration_required_mask |= missing_calibration_mask;

		Photometer_FinishScanFailure(command,
				CAN_PHOTOMETER_SCAN_STATUS_CAL_REQUIRED,
				CAN_ERR_PHOT_CALIBRATION_REQUIRED,
				CAN_PHOTOMETER_STATE_NEED_CALIBRATION);
		return;
	}

	s_photometer.last_scan_status = scan_status;
	s_photometer.last_executor_nack = CAN_ERR_NONE;
	s_photometer.scan_count++;
	s_photometer.busy = false;
	s_photometer.active_cmd_code = 0U;
	s_photometer.state = CAN_PHOTOMETER_STATE_READY;

	Photometer_SendScanData(command, requested_mask);
	CAN_SendDone(command->cmd_code, command->photometer_id);
}

void app_start_task_photometer(void *argument)
{
	Photometer_InitRuntimeState();

	/*
	 * Apply safe startup gain to MCP devices.
	 * This is not calibration: after a successful write the controller still
	 * stays in NEED_CALIBRATION until PHOTOMETER_CALIBRATE completes.
	 */
	(void)Photometer_ApplyGainMask(s_photometer.supported_wavelength_mask);

	/*
	 * ADS8688 internal reference startup / PWR_DN recovery guard.
	 * RST/PD is not pulsed by firmware; ADC_RST stays HIGH.
	 */
	osDelay(PHOTOMETER_ADS_STARTUP_READY_DELAY_MS);

	PhotometerCommand_t command;

	(void)argument;

	for (;;) {

		AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

		if (osMessageQueueGet(photometer_queueHandle, &command, NULL, 100U) == osOK) {
			/*
			 * Photometer domain command handling.
			 * SCAN uses current gain_code[] and ADS8688 readout.
			 * CALIBRATE remains pending until calibration logic is implemented.
			 */

			switch (command.cmd_code) {
			case CAN_CMD_PHOTOMETER_SCAN:
				Photometer_HandleScan(&command);
				break;

			case CAN_CMD_PHOTOMETER_GET_WAVELENGTHS:
				Photometer_HandleGetWavelengths(&command);
				break;

			default:
				s_photometer.last_executor_nack = CAN_ERR_UNKNOWN_CMD;
				CAN_SendNack(command.cmd_code, CAN_ERR_UNKNOWN_CMD);
				break;
			}
		}
	}
}
