/*
 * task_photometer.h
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#ifndef INC_TASKS_TASK_PHOTOMETER_H_
#define INC_TASKS_TASK_PHOTOMETER_H_

#include "app_config.h"
#include <stdint.h>

/*
 * Photometer runtime snapshot type.
 *
 * Reserved for future optional read-only engineering diagnostics described by
 * dds240_global_config.h as CAN_CMD_SRV_GET_DIAG_CAPS / GET_DIAG_BLOCK and
 * CAN_DIAG_BLOCK_PHOTOMETER_* selectors. Current firmware does not advertise
 * or route those blocks. This snapshot is not part of F007 GET_STATUS.
 */
typedef struct {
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
} PhotometerStatusSnapshot_t;

void Photometer_GetStatusSnapshot(PhotometerStatusSnapshot_t *out);

void app_start_task_photometer(void *argument);

#endif /* INC_TASKS_TASK_PHOTOMETER_H_ */
