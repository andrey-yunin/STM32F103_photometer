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
 * Состояние контроллера фотометра.
 *
 * Владелец состояния: только task_photometer.
 * Dispatcher сюда не пишет: он только кладет PhotometerCommand_t в очередь.
 * Драйверы MCP/ADC/GPIO этого состояния не знают.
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

    for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
    	if ((s_photometer.supported_wavelength_mask & (1U << i)) != 0U) {
    		wavelengths[count++] = s_wavelength_nm[i];
    	}
    }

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


void app_start_task_photometer(void *argument)
{
	Photometer_InitRuntimeState();

    PhotometerCommand_t command;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(photometer_queueHandle, &command, NULL, 100U) == osOK) {
            /*
             * Доменный слой фотометра.
             * обработка доменных команд фотометра; scan/calibrate пока не
             * реализованы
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
