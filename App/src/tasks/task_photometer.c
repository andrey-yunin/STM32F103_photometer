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
#include <string.h>

/*
 * Photometer controller runtime state.
 *
 * Owner: task_photometer only.
 * Dispatcher does not write this state; it only queues PhotometerCommand_t.
 * MCP/ADC/GPIO drivers do not know about this state.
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

    for (uint8_t i = 0; i < PHOTOMETER_CHANNEL_COUNT; i++) {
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
		670U };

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
 * Convert device-driver failures into executor-level NACK codes.
 *
 * SPI transport failures are separated from MCP/domain failures so diagnostics
 * can later show whether the fault is bus-level or device/API-level.
 */
static uint16_t Photometer_MapMcpStatusToNack(Mcp41100Status_t status)
{
    switch (status) {
    case MCP41100_OK:
        return CAN_ERR_NONE;

    case MCP41100_SPI_INVALID_DEVICE:
    case MCP41100_SPI_INVALID_ARG:
    case MCP41100_SPI_MUTEX_TIMEOUT:
    case MCP41100_SPI_ISR_CONTEXT:
    case MCP41100_SPI_TIMEOUT:
    case MCP41100_SPI_HAL_ERROR:
        return CAN_ERR_PHOT_SPI_ERROR;

    case MCP41100_INVALID_DEVICE:
    case MCP41100_INVALID_ARG:
    case MCP41100_INTERNAL_ERROR:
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

        if (status == MCP41100_OK) {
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

void app_start_task_photometer(void *argument)
{
	Photometer_InitRuntimeState();

	/*
	 * Apply safe startup gain to MCP devices.
	 * This is not calibration: after a successful write the controller still
	 * stays in NEED_CALIBRATION until PHOTOMETER_CALIBRATE completes.
	 */
	(void)Photometer_ApplyGainMask(s_photometer.supported_wavelength_mask);

    PhotometerCommand_t command;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(photometer_queueHandle, &command, NULL, 100U) == osOK) {
            /*
             * Photometer domain command handling.
             * SCAN and CALIBRATE are intentionally left pending until ADC and
             * optical timing are implemented.
             */

        	switch (command.cmd_code) {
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
