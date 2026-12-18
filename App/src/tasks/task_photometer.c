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
#include "drivers/mcp41100_driver.h"
#include "drivers/ads8688_driver.h"
#include "tasks/task_watchdog.h"

#include <string.h>

#define PHOTOMETER_MCP_SETTLE_MS             2U
#define PHOTOMETER_OPTICAL_SETTLE_MS         10U

/*
 * ADS8688 raw-code windows.
 *
 * The bipolar windows apply to the factory +/-10.24 V range, where 0 V is
 * mid-scale (0x8000). The unipolar 0..5.12 V range maps 0 V to 0x0000 and the
 * +5 V op-amp rail to about 0xFA00, so the windows follow the configured range.
 */
#if (PHOTOMETER_ADS_RANGE_CODE == 0x06U)
#define PHOTOMETER_ADC_LOW_FAULT_RAW         0U
#define PHOTOMETER_ADC_LOW_WARN_RAW          0U
#define PHOTOMETER_ADC_HIGH_WARN_RAW         63000U
#define PHOTOMETER_ADC_HIGH_FAULT_RAW        64500U
#else
#define PHOTOMETER_ADC_LOW_FAULT_RAW         2048U
#define PHOTOMETER_ADC_LOW_WARN_RAW          8192U
#define PHOTOMETER_ADC_HIGH_WARN_RAW         57343U
#define PHOTOMETER_ADC_HIGH_FAULT_RAW        63487U
#endif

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
void Photometer_GetStatusSnapshot(PhotometerStatusSnapshot_t *out) {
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
	out->calibration_recommended_mask =
			s_photometer.calibration_recommended_mask;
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

static void Photometer_InitRuntimeState(void) {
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

static const uint16_t s_wavelength_nm[PHOTOMETER_CHANNEL_COUNT] = { 340U, 405U,
		450U, 510U, 546U, 578U, 630U, 670U };

/*
 * DATA sequence follows the common executor DATA format:
 * bit7 marks EOT, bits 6..0 carry the frame index.
 */
static uint8_t Photometer_MakeSequence(uint8_t index, bool is_last) {
	uint8_t sequence = (uint8_t) (index & CAN_DATA_SEQ_INDEX_MASK);
	if (is_last) {
		sequence |= CAN_DATA_SEQ_EOT_MASK;
	}
	return sequence;
}

static void Photometer_WriteLe16(uint8_t *data, uint16_t value) {
	data[0] = (uint8_t) (value & 0xFFU);
	data[1] = (uint8_t) ((value >> 8) & 0xFFU);
}

static void Photometer_HandleGetWavelength(const PhotometerCommand_t *command) {
	uint8_t channel = command->wavelength_channel;
	uint8_t bit = (uint8_t) (1U << channel);
	uint8_t data[CAN_DATA_PAYLOAD_MAX] = { 0 };

	/*
	 * Low-level 0x0403 is channel-based. Host-level 0x6300 remains plural; the
	 * Conductor queries channels 0..7 and aggregates the Host response.
	 */
	if ((s_photometer.supported_wavelength_mask & bit) == 0U) {
		CAN_SendNack(command->cmd_code, CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH);
		return;
	}

	data[0] = channel;
	Photometer_WriteLe16(&data[1], s_wavelength_nm[channel]);

	CAN_SendData(command->cmd_code, Photometer_MakeSequence(0U, true), data,
			sizeof(data));
	CAN_SendDone(command->cmd_code, channel);
}

/*
 * Domain channel -> physical MCP mapping.
 *
 * The MCP driver deals with physical SPI devices only. Wavelength meaning stays
 * here, in the photometer controller.
 */
static const Mcp41100Device_t s_mcp_by_channel[PHOTOMETER_CHANNEL_COUNT] = {
		MCP41100_DEVICE_0, MCP41100_DEVICE_1, MCP41100_DEVICE_2,
		MCP41100_DEVICE_3, MCP41100_DEVICE_4, MCP41100_DEVICE_5,
		MCP41100_DEVICE_6, MCP41100_DEVICE_7 };

/*
 * Domain channel -> physical ADS8688 channel mapping.
 *
 * Wavelength meaning stays in the photometer controller. The ADS8688 driver
 * only receives physical ADC channel numbers.
 */
static const Ads8688Channel_t s_ads_by_channel[PHOTOMETER_CHANNEL_COUNT] = {
		ADS8688_CHANNEL_0, ADS8688_CHANNEL_1, ADS8688_CHANNEL_2,
		ADS8688_CHANNEL_3, ADS8688_CHANNEL_4, ADS8688_CHANNEL_5,
		ADS8688_CHANNEL_6, ADS8688_CHANNEL_7 };

/*
 * Convert device-driver failures into executor-level NACK codes.
 *
 * SPI transport failures are separated from MCP/domain failures so diagnostics
 * can later show whether the fault is bus-level or device/API-level.
 */
static uint16_t Photometer_MapMcpStatusToNack(Mcp41100Status_t status) {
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

static bool Photometer_ApplyGainMask(uint8_t wavelength_mask) {
	bool success = true;
	uint16_t last_nack = CAN_ERR_NONE;

	/*
	 * Apply the current RAM gain_code[] to every selected wavelength channel.
	 * This is not calibration: it only pushes already selected wiper values to
	 * the MCP41100 devices.
	 */
	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		uint8_t bit = (uint8_t) (1U << i);

		if ((wavelength_mask & bit) == 0U) {
			continue;
		}

		Mcp41100Status_t status = Mcp41100_WriteWiper(s_mcp_by_channel[i],
				s_photometer.gain_code[i]);

		if (status == MCP41100_FRAME_SENT) {
			s_photometer.mcp_error_mask &= (uint8_t) ~bit;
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
		s_photometer.last_calibration_status =
				CAN_PHOTOMETER_CAL_STATUS_MCP_ERROR;
	}
	return success;
}

/*
 * Convert ADS8688 driver failures into executor-level NACK codes.
 */
static uint16_t Photometer_MapAdsStatusToNack(Ads8688Status_t status) {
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
 * Finish a failed scan transaction.
 *
 * A scan failure is terminal: after NACK the executor must not send DATA or DONE
 * for the same command transaction.
 */
static void Photometer_FinishScanFailure(const PhotometerCommand_t *command,
		uint8_t scan_status, uint16_t nack, uint8_t next_state) {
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
static bool Photometer_EvaluateRaw(uint8_t channel, uint16_t raw,
		uint8_t *scan_status, uint16_t *nack) {
	uint8_t bit = (uint8_t) (1U << channel);

	if (raw < PHOTOMETER_ADC_LOW_FAULT_RAW) {
		s_photometer.adc_underflow_mask |= bit;
		s_photometer.adc_overflow_mask &= (uint8_t) ~bit;
		s_photometer.calibration_required_mask |= bit;

		*scan_status = CAN_PHOTOMETER_SCAN_STATUS_ADC_UNDER_RANGE;
		*nack = CAN_ERR_PHOT_ADC_UNDER_RANGE;
		return false;
	}

	if (raw > PHOTOMETER_ADC_HIGH_FAULT_RAW) {
		s_photometer.adc_overflow_mask |= bit;
		s_photometer.adc_underflow_mask &= (uint8_t) ~bit;
		s_photometer.calibration_required_mask |= bit;

		*scan_status = CAN_PHOTOMETER_SCAN_STATUS_ADC_OVER_RANGE;
		*nack = CAN_ERR_PHOT_ADC_OVER_RANGE;
		return false;
	}

	if (raw <= PHOTOMETER_ADC_LOW_WARN_RAW) {
		s_photometer.adc_underflow_mask |= bit;
		s_photometer.adc_overflow_mask &= (uint8_t) ~bit;
		s_photometer.calibration_recommended_mask |= bit;

		if (*scan_status == CAN_PHOTOMETER_SCAN_STATUS_OK) {
			*scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED;
		}

		return true;
	}

	if (raw >= PHOTOMETER_ADC_HIGH_WARN_RAW) {
		s_photometer.adc_overflow_mask |= bit;
		s_photometer.adc_underflow_mask &= (uint8_t) ~bit;
		s_photometer.calibration_recommended_mask |= bit;

		if (*scan_status == CAN_PHOTOMETER_SCAN_STATUS_OK) {
			*scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED;
		}

		return true;
	}

	s_photometer.adc_underflow_mask &= (uint8_t) ~bit;
	s_photometer.adc_overflow_mask &= (uint8_t) ~bit;
	s_photometer.calibration_recommended_mask &= (uint8_t) ~bit;

	return true;
}

/*
 * Send one scan result in the low-level photometer DATA packing.
 * Host mask aggregation belongs to the Conductor, not to this executor task.
 */
static void Photometer_SendScanData(const PhotometerCommand_t *command,
		uint8_t channel, uint8_t scan_status) {
	uint8_t data[CAN_DATA_PAYLOAD_MAX] = { 0 };

	data[0] = channel;
	data[1] = scan_status;
	Photometer_WriteLe16(&data[2], s_photometer.last_adc_raw[channel]);
	data[4] = s_photometer.gain_code[channel];

	CAN_SendData(command->cmd_code, Photometer_MakeSequence(0U, true), data,
			sizeof(data));
}

/*
 * Execute one low-level photometer scan.
 *
 * This is production-shaped, but it does not fake success on a no-ADS bench.
 * If the ADS8688 readout is invalid, the transaction ends with NACK and no
 * DATA/DONE frames are emitted.
 */
static void Photometer_HandleScan(const PhotometerCommand_t *command) {
	uint8_t channel = command->wavelength_channel;
	uint8_t requested_mask = (uint8_t) (1U << channel);
	uint8_t scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	uint16_t nack = CAN_ERR_NONE;

	if ((s_photometer.supported_wavelength_mask & requested_mask) == 0U) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_INVALID_WL_MASK,
		CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH, s_photometer.state);
		return;
	}

	if (s_photometer.busy) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_BUSY,
		CAN_ERR_DEVICE_BUSY, s_photometer.state);
		return;
	}

	if ((s_photometer.state == CAN_PHOTOMETER_STATE_FAULT)
			|| (s_photometer.state == CAN_PHOTOMETER_STATE_SAFE_STATE)) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_NOT_READY,
		CAN_ERR_PHOT_NOT_READY, s_photometer.state);
		return;
	}

	s_photometer.busy = true;
	s_photometer.active_cmd_code = command->cmd_code;
	s_photometer.state = CAN_PHOTOMETER_STATE_BUSY_SCAN;
	s_photometer.last_scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	s_photometer.last_executor_nack = CAN_ERR_NONE;

	s_photometer.mcp_error_mask &= (uint8_t) ~requested_mask;
	s_photometer.adc_error_mask &= (uint8_t) ~requested_mask;

	if (!Photometer_ApplyGainMask(requested_mask)) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_MCP_ERROR, s_photometer.last_executor_nack,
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

	uint16_t raw = 0U;
	Ads8688Status_t ads_status = Ads8688_ReadChannel(s_ads_by_channel[channel],
			&raw);

	if (ads_status != ADS8688_OK) {
		s_photometer.last_adc_raw[channel] = 0U;
		s_photometer.adc_error_mask |= requested_mask;

		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_ADC_ERROR,
				Photometer_MapAdsStatusToNack(ads_status),
				CAN_PHOTOMETER_STATE_FAULT);
		return;
	}

	s_photometer.last_adc_raw[channel] = raw;
	s_photometer.adc_error_mask &= (uint8_t) ~requested_mask;
	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

	bool raw_in_range = Photometer_EvaluateRaw(channel, raw, &scan_status,
			&nack);

	/*
	 * A physically readable raw value is still not a valid scan result if the
	 * requested wavelength calibration is missing or marked required.
	 */
	uint8_t not_valid_mask = (uint8_t) (requested_mask
			& (uint8_t) ~s_photometer.calibration_valid_mask);
	uint8_t required_mask = (uint8_t) (requested_mask
			& s_photometer.calibration_required_mask);
	uint8_t missing_calibration_mask =
			(uint8_t) (not_valid_mask | required_mask);

	/*
	 * Soft scan contract: a readable raw value is returned even when the
	 * channel is not calibrated or is outside the bring-up window. The
	 * per-channel scan_status tells the host what needs attention; only an
	 * ADC transport/protocol failure aborts the transaction with NACK.
	 */
	(void)nack;

	if (missing_calibration_mask != 0U) {
		s_photometer.calibration_required_mask |= missing_calibration_mask;

		if ((scan_status != CAN_PHOTOMETER_SCAN_STATUS_ADC_UNDER_RANGE)
				&& (scan_status
						!= CAN_PHOTOMETER_SCAN_STATUS_ADC_OVER_RANGE)) {
			scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_REQUIRED;
		}
	}

	s_photometer.last_scan_status = scan_status;
	s_photometer.last_executor_nack = CAN_ERR_NONE;
	s_photometer.scan_count++;
	s_photometer.busy = false;
	s_photometer.active_cmd_code = 0U;
	s_photometer.state = ((missing_calibration_mask != 0U) || (!raw_in_range))
			? CAN_PHOTOMETER_STATE_NEED_CALIBRATION
			: CAN_PHOTOMETER_STATE_READY;

	Photometer_SendScanData(command, channel, scan_status);
	CAN_SendDone(command->cmd_code, channel);
}

/*
 * Execute one batch channel read.
 *
 * SCAN_CHANNELS (0x0404) is the executor-domain batch form of SCAN for one
 * optical position: it returns one DATA frame per active channel and one DONE.
 * It does not move the reaction disk and it is not the Host 0x6000 recipe.
 * A channel with an ADC failure is reported as DATA with ADC_ERROR; the
 * transaction is NACKed only when no channel produced any DATA. Channel 0
 * (340 nm) is skipped here because the current board has no 340 nm photodiode;
 * single-channel SCAN keeps ch0.
 */
static void Photometer_HandleScanChannels(const PhotometerCommand_t *command) {
	uint8_t scan_mask = (uint8_t) (CAN_PHOTOMETER_WL_ALL_MASK
			& (uint8_t) ~CAN_PHOTOMETER_WL_340_MASK);
	uint8_t aggregate_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	uint16_t aggregate_nack = CAN_ERR_NONE;
	uint8_t sent_count = 0U;
	uint8_t channel;

	scan_mask &= s_photometer.supported_wavelength_mask;

	if (scan_mask == 0U) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_INVALID_WL_MASK,
		CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH, s_photometer.state);
		return;
	}

	if (s_photometer.busy) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_BUSY,
		CAN_ERR_DEVICE_BUSY, s_photometer.state);
		return;
	}

	if ((s_photometer.state == CAN_PHOTOMETER_STATE_FAULT)
			|| (s_photometer.state == CAN_PHOTOMETER_STATE_SAFE_STATE)) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_NOT_READY,
		CAN_ERR_PHOT_NOT_READY, s_photometer.state);
		return;
	}

	s_photometer.busy = true;
	s_photometer.active_cmd_code = command->cmd_code;
	s_photometer.state = CAN_PHOTOMETER_STATE_BUSY_SCAN;
	s_photometer.last_scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
	s_photometer.last_executor_nack = CAN_ERR_NONE;

	s_photometer.mcp_error_mask &= (uint8_t) ~scan_mask;
	s_photometer.adc_error_mask &= (uint8_t) ~scan_mask;

	if (!Photometer_ApplyGainMask(scan_mask)) {
		Photometer_FinishScanFailure(command,
		CAN_PHOTOMETER_SCAN_STATUS_MCP_ERROR, s_photometer.last_executor_nack,
		CAN_PHOTOMETER_STATE_FAULT);
		return;
	}

	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

	/*
	 * One common settle window is enough for SCAN_CHANNELS: the MCP wipers are
	 * written once and the lamp is steady. The ADC channels are then read
	 * back-to-back, giving a near-simultaneous snapshot for the host graph.
	 */
	osDelay(PHOTOMETER_MCP_SETTLE_MS);
	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);
	osDelay(PHOTOMETER_OPTICAL_SETTLE_MS);
	AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

	for (channel = 0U; channel < CAN_PHOTOMETER_CHANNEL_COUNT; channel++) {
		uint8_t bit = (uint8_t) (1U << channel);
		uint8_t scan_status = CAN_PHOTOMETER_SCAN_STATUS_OK;
		uint16_t nack = CAN_ERR_NONE;
		uint16_t raw = 0U;
		Ads8688Status_t ads_status;
		uint8_t not_valid_mask;
		uint8_t required_mask;
		uint8_t missing_calibration_mask;

		if ((scan_mask & bit) == 0U) {
			continue;
		}

		AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

		ads_status = Ads8688_ReadChannel(s_ads_by_channel[channel], &raw);

		if (ads_status != ADS8688_OK) {
			s_photometer.last_adc_raw[channel] = 0U;
			s_photometer.adc_error_mask |= bit;

			if (aggregate_nack == CAN_ERR_NONE) {
				aggregate_nack = Photometer_MapAdsStatusToNack(ads_status);
			}

			scan_status = CAN_PHOTOMETER_SCAN_STATUS_ADC_ERROR;
			if (scan_status > aggregate_status) {
				aggregate_status = scan_status;
			}

			/*
			 * Variant B: keep the per-channel error visible in the DATA
			 * stream instead of aborting the whole scan cycle.
			 */
			Photometer_SendScanData(command, channel, scan_status);
			sent_count++;
			continue;
		}

		s_photometer.last_adc_raw[channel] = raw;
		s_photometer.adc_error_mask &= (uint8_t) ~bit;

		(void) Photometer_EvaluateRaw(channel, raw, &scan_status, &nack);

		not_valid_mask = (uint8_t) (bit
				& (uint8_t) ~s_photometer.calibration_valid_mask);
		required_mask = (uint8_t) (bit
				& s_photometer.calibration_required_mask);
		missing_calibration_mask =
				(uint8_t) (not_valid_mask | required_mask);

		if (missing_calibration_mask != 0U) {
			s_photometer.calibration_required_mask |=
					missing_calibration_mask;

			if ((scan_status != CAN_PHOTOMETER_SCAN_STATUS_ADC_UNDER_RANGE)
					&& (scan_status
							!= CAN_PHOTOMETER_SCAN_STATUS_ADC_OVER_RANGE)) {
				scan_status = CAN_PHOTOMETER_SCAN_STATUS_CAL_REQUIRED;
			}
		}

		if (scan_status > aggregate_status) {
			aggregate_status = scan_status;
		}

		Photometer_SendScanData(command, channel, scan_status);
		sent_count++;
	}

	s_photometer.busy = false;
	s_photometer.active_cmd_code = 0U;
	s_photometer.last_scan_status = aggregate_status;
	s_photometer.last_executor_nack = aggregate_nack;
	s_photometer.scan_count += sent_count;

	if (sent_count == 0U) {
		s_photometer.state = CAN_PHOTOMETER_STATE_NEED_CALIBRATION;
		CAN_SendNack(command->cmd_code,
				(aggregate_nack != CAN_ERR_NONE) ? aggregate_nack
						: CAN_ERR_PHOT_ADC_ERROR);
		return;
	}

	s_photometer.state =
			((aggregate_status == CAN_PHOTOMETER_SCAN_STATUS_OK)
					|| (aggregate_status
							== CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED))
					? CAN_PHOTOMETER_STATE_READY
					: CAN_PHOTOMETER_STATE_NEED_CALIBRATION;

	CAN_SendDone(command->cmd_code, 0xFFU);
}

/*
 * Apply a new MCP41100 wiper value to one photometer channel.
 *
 * SRV_PHOTOMETER_SET_GAIN (0xF401) is a service-plane override: it changes the
 * analog gain and updates the runtime gain_code[] used by the next SCAN and
 * SCAN_CHANNELS DATA frame. It lives in the service namespace because it
 * overrides the executor's own gain-calibration decision; the Conductor never
 * sends it. The value is RAM-only and returns to 0x80 after reset.
 */
static void Photometer_HandleSetGain(const PhotometerCommand_t *command) {
	uint8_t channel = command->wavelength_channel;
	uint8_t bit;
	Mcp41100Status_t mcp_status;

	if ((channel == CAN_PHOTOMETER_CHANNEL_340)
			|| (channel >= CAN_PHOTOMETER_CHANNEL_COUNT)) {
		s_photometer.last_executor_nack =
				CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH;
		CAN_SendNack(command->cmd_code,
				CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH);
		return;
	}

	bit = (uint8_t) (1U << channel);

	if (s_photometer.busy) {
		s_photometer.last_executor_nack = CAN_ERR_DEVICE_BUSY;
		CAN_SendNack(command->cmd_code, CAN_ERR_DEVICE_BUSY);
		return;
	}

	if ((s_photometer.state == CAN_PHOTOMETER_STATE_FAULT)
			|| (s_photometer.state == CAN_PHOTOMETER_STATE_SAFE_STATE)) {
		s_photometer.last_executor_nack = CAN_ERR_PHOT_NOT_READY;
		CAN_SendNack(command->cmd_code, CAN_ERR_PHOT_NOT_READY);
		return;
	}

	mcp_status = Mcp41100_WriteWiper(s_mcp_by_channel[channel],
			command->gain_code);

	if (mcp_status != MCP41100_FRAME_SENT) {
		s_photometer.mcp_error_mask |= bit;
		s_photometer.last_executor_nack = CAN_ERR_PHOT_MCP_ERROR;
		s_photometer.state = CAN_PHOTOMETER_STATE_FAULT;
		CAN_SendNack(command->cmd_code, CAN_ERR_PHOT_MCP_ERROR);
		return;
	}

	s_photometer.gain_code[channel] = command->gain_code;
	s_photometer.mcp_error_mask &= (uint8_t) ~bit;
	s_photometer.calibration_valid_mask &= (uint8_t) ~bit;
	s_photometer.calibration_required_mask |= bit;
	s_photometer.last_executor_nack = CAN_ERR_NONE;

	CAN_SendDone(command->cmd_code, channel);
}

static void Photometer_HandleCalibrate(const PhotometerCommand_t *command) {
	uint8_t channel = command->wavelength_channel;
	uint8_t requested_mask = (uint8_t) (1U << channel);

	if ((s_photometer.supported_wavelength_mask & requested_mask) == 0U) {
		s_photometer.last_executor_nack = CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH;
		CAN_SendNack(command->cmd_code, CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH);
		return;
	}

	if (s_photometer.busy) {
		s_photometer.last_executor_nack = CAN_ERR_DEVICE_BUSY;
		CAN_SendNack(command->cmd_code, CAN_ERR_DEVICE_BUSY);
		return;
	}

	/*
	 * Calibration backend is intentionally not faked. The Conductor/Host path
	 * can exercise domain error mapping without marking calibration valid.
	 */
	(void) command->calibration_type;
	s_photometer.last_calibration_status = CAN_PHOTOMETER_CAL_STATUS_FAILED;
	s_photometer.last_executor_nack = CAN_ERR_PHOT_CALIBRATION_FAILED;
	s_photometer.calibration_failed_mask |= requested_mask;
	s_photometer.calibration_required_mask |= requested_mask;
	s_photometer.calibration_fail_count++;
	s_photometer.state = CAN_PHOTOMETER_STATE_NEED_CALIBRATION;

	CAN_SendNack(command->cmd_code, CAN_ERR_PHOT_CALIBRATION_FAILED);
}

void app_start_task_photometer(void *argument) {
	Photometer_InitRuntimeState();

	/*
	 * Apply safe startup gain to MCP devices.
	 * This is not calibration: after a successful write the controller still
	 * stays in NEED_CALIBRATION until PHOTOMETER_CALIBRATE completes.
	 */
	(void) Photometer_ApplyGainMask(s_photometer.supported_wavelength_mask);

	/*
	 * ADS8688 internal reference startup / PWR_DN recovery guard.
	 * RST/PD is not pulsed by firmware; ADC_RST stays HIGH.
	 */
	osDelay(PHOTOMETER_ADS_STARTUP_READY_DELAY_MS);

	/*
	 * Configure the ADS8688 input range before the first SCAN.
	 *
	 * The factory default is the bipolar +/-10.24 V range; the photometer
	 * front end is unipolar 0..5 V, so the startup value is 0..5.12 V
	 * (range code 0x06). A failed write is treated as an ADC fault and
	 * blocks SCAN until the next reset.
	 */
	{
		Ads8688Status_t ads_range_status =
				Ads8688_SetRangeAll((uint8_t)PHOTOMETER_ADS_RANGE_CODE);

		if (ads_range_status != ADS8688_OK) {
			s_photometer.state = CAN_PHOTOMETER_STATE_FAULT;
			s_photometer.last_scan_status =
					CAN_PHOTOMETER_SCAN_STATUS_ADC_ERROR;
			s_photometer.last_executor_nack =
					Photometer_MapAdsStatusToNack(ads_range_status);
		}
	}

	PhotometerCommand_t command;

	(void) argument;

	for (;;) {

		AppWatchdog_Heartbeat(APP_WDG_CLIENT_PHOTOMETER);

		if (osMessageQueueGet(photometer_queueHandle, &command, NULL, 100U)
				== osOK) {
			/*
			 * Photometer domain command handling.
			 * SCAN uses current gain_code[] and ADS8688 readout.
			 * CALIBRATE remains pending until calibration logic is implemented.
			 */

			switch (command.cmd_code) {
			case CAN_CMD_PHOTOMETER_SCAN:
				Photometer_HandleScan(&command);
				break;

			case CAN_CMD_PHOTOMETER_SCAN_CHANNELS:
				Photometer_HandleScanChannels(&command);
				break;

			case CAN_CMD_SRV_PHOTOMETER_SET_GAIN:
				Photometer_HandleSetGain(&command);
				break;

			case CAN_CMD_PHOTOMETER_CALIBRATE:
				Photometer_HandleCalibrate(&command);
				break;

			case CAN_CMD_PHOTOMETER_GET_WAVELENGTH:
				Photometer_HandleGetWavelength(&command);
				break;

			default:
				s_photometer.last_executor_nack = CAN_ERR_UNKNOWN_CMD;
				CAN_SendNack(command.cmd_code, CAN_ERR_UNKNOWN_CMD);
				break;
			}
		}
	}
}
