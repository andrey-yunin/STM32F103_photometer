/*
 * task_dispatcher.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_dispatcher.h"
#include "tasks/task_photometer.h"

#include "app_config.h"
#include "app_flash.h"
#include "app_queues.h"
#include "can_protocol.h"
#include "cmsis_os.h"
#include "main.h"
#include "ads8688_driver.h"
#include "mcp41100_driver.h"
#include "tasks/task_can_handler.h"

#include <string.h>

#define DISPATCHER_COMMON_STATUS_METRIC_COUNT       18U
#define DISPATCHER_PHOTOMETER_FIXED_METRIC_COUNT    19U
#define DISPATCHER_PHOTOMETER_CHANNEL_METRIC_COUNT  (PHOTOMETER_CHANNEL_COUNT * 2U)
#define DISPATCHER_STATUS_METRIC_COUNT              \
        (DISPATCHER_COMMON_STATUS_METRIC_COUNT +      \
         DISPATCHER_PHOTOMETER_FIXED_METRIC_COUNT +   \
         DISPATCHER_PHOTOMETER_CHANNEL_METRIC_COUNT)

#define DISPATCHER_WAIT_MS    100U
#define DISPATCHER_UID_LEN    12U

static bool Dispatcher_IsServiceCommand(uint16_t cmd_code)
{
    return (cmd_code == CAN_CMD_SRV_GET_DEVICE_INFO) ||
            (cmd_code == CAN_CMD_SRV_REBOOT) ||
            (cmd_code == CAN_CMD_SRV_FLASH_COMMIT) ||
            (cmd_code == CAN_CMD_SRV_GET_UID) ||
            (cmd_code == CAN_CMD_SRV_SET_NODE_ID) ||
            (cmd_code == CAN_CMD_SRV_FACTORY_RESET) ||
            (cmd_code == CAN_CMD_SRV_GET_STATUS);
}

static bool Dispatcher_IsPhotometerCommand(uint16_t cmd_code)
{
    return (cmd_code == CAN_CMD_PHOTOMETER_SCAN) ||
            (cmd_code == CAN_CMD_PHOTOMETER_CALIBRATE) ||
            (cmd_code == CAN_CMD_PHOTOMETER_GET_WAVELENGTHS);
}

static bool Dispatcher_IsDirectCommand(const ParsedCanCommand_t *parsed)
{
    return parsed->dst_addr != CAN_ADDR_BROADCAST;
}

static bool Dispatcher_IsBroadcastAllowed(const ParsedCanCommand_t *parsed)
{
    /*
     * Broadcast is intentionally narrow.
     *
     * Discovery may be broadcast. Reset, node provisioning, status and domain
     * operations must be addressed directly to avoid multiple executors
     * responding or changing state at once.
     */
    if (Dispatcher_IsDirectCommand(parsed)) {
        return true;
    }

    return parsed->cmd_code == CAN_CMD_SRV_GET_DEVICE_INFO;
}

static bool Dispatcher_IsValidNodeId(uint8_t node_id)
{
    return (node_id >= CAN_DYNAMIC_NODE_ID_MIN) &&
           (node_id <= CAN_DYNAMIC_NODE_ID_MAX) &&
           (node_id != CAN_ADDR_CONDUCTOR);
}

static uint16_t Dispatcher_ReadLe16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint8_t Dispatcher_MakeSequence(uint8_t index, bool is_last)
{
    uint8_t sequence = (uint8_t)(index & CAN_DATA_SEQ_INDEX_MASK);

    if (is_last) {
        sequence |= CAN_DATA_SEQ_EOT_MASK;
    }

    return sequence;
}

static void Dispatcher_WriteLe32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8) & 0xFFU);
    data[2] = (uint8_t)((value >> 16) & 0xFFU);
    data[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void Dispatcher_GetMcuUid(uint8_t uid[DISPATCHER_UID_LEN])
{
    /*
     * STM32F103 exposes 96-bit UID as three 32-bit words.
     * We serialize each word little-endian to keep DATA payload rules uniform.
     */
    Dispatcher_WriteLe32(&uid[0], HAL_GetUIDw0());
    Dispatcher_WriteLe32(&uid[4], HAL_GetUIDw1());
    Dispatcher_WriteLe32(&uid[8], HAL_GetUIDw2());
}

static void Dispatcher_SendStatusMetric(uint16_t cmd_code,
                                        uint8_t sequence_index,
                                        bool is_last,
                                        uint16_t metric_id,
                                        uint32_t value)
{
	uint8_t data[CAN_DATA_PAYLOAD_MAX];

	/*
	 * F007 GET_STATUS DATA payload:
	 * bytes 0..1: metric_id, uint16 little-endian;
	 * bytes 2..5: value, uint32 little-endian.
	 */
	data[0] = (uint8_t)(metric_id & 0xFFU);
	data[1] = (uint8_t)((metric_id >> 8) & 0xFFU);
	Dispatcher_WriteLe32(&data[2], value);

	CAN_SendData(cmd_code,
			Dispatcher_MakeSequence(sequence_index, is_last),
			data,
			sizeof(data));
}

/*
 * Send one F007 metric and advance the DATA sequence.
 *
 * The EOT bit is set only on the last metric frame in the whole status
 * response, including common and photometer-domain metrics.
 */
static void Dispatcher_SendStatusMetricNext(uint16_t cmd_code,
		uint8_t *sequence_index,
		uint16_t metric_id,
		uint32_t value)
{
	bool is_last = ((*sequence_index + 1U) >= DISPATCHER_STATUS_METRIC_COUNT);

	Dispatcher_SendStatusMetric(cmd_code,
			*sequence_index,
			is_last,
			metric_id,
			value);

	(*sequence_index)++;
}

static void Dispatcher_SendDeviceInfo(uint16_t cmd_code)
{
    uint8_t uid[DISPATCHER_UID_LEN];
    uint8_t data[CAN_DATA_PAYLOAD_MAX];

    Dispatcher_GetMcuUid(uid);

    /*
     * F001 GET_DEVICE_INFO follows the executor reference format:
     * DATA0: device_type, fw_major, fw_minor, channel_count, uid[0..1]
     * DATA1: uid[2..7]
     * DATA2: uid[8..11], reserved[0..1]
     */
    data[0] = CAN_DEVICE_TYPE_PHOTOMETER;
    data[1] = FW_REV_MAJOR;
    data[2] = FW_REV_MINOR;
    data[3] = PHOTOMETER_CHANNEL_COUNT;
    data[4] = uid[0];
    data[5] = uid[1];
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(0U, false), data, sizeof(data));

    memcpy(data, &uid[2], sizeof(data));
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(1U, false), data, sizeof(data));

    memset(data, 0, sizeof(data));
    memcpy(data, &uid[8], 4U);
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(2U, true), data, sizeof(data));

    CAN_SendDone(cmd_code, PHOTOMETER_ID_DEFAULT);
}

static void Dispatcher_SendUid(uint16_t cmd_code)
{
    uint8_t uid[DISPATCHER_UID_LEN];
    uint8_t data[CAN_DATA_PAYLOAD_MAX];

    /*
     * F004 GET_UID returns the full 96-bit STM32 UID in two DATA frames.
     */
    Dispatcher_GetMcuUid(uid);

    memcpy(data, &uid[0], sizeof(data));
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(0U, false), data, sizeof(data));

    memcpy(data, &uid[6], sizeof(data));
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(1U, true), data, sizeof(data));

    CAN_SendDone(cmd_code, PHOTOMETER_ID_DEFAULT);
}

static void Dispatcher_SendStatus(uint16_t cmd_code)
{
	CanDiagnostics_t diag;
	PhotometerStatusSnapshot_t photometer;
	Mcp41100Diagnostics_t mcp;
	Ads8688Diagnostics_t ads;
	uint8_t seq = 0U;

	/*
	 * Snapshot once so all metric DATA frames describe one diagnostics state.
	 */
	CAN_Diagnostics_GetSnapshot(&diag);
	Photometer_GetStatusSnapshot(&photometer);
	Mcp41100_GetDiagnostics(&mcp);
	Ads8688_GetDiagnostics(&ads);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_RX_TOTAL, diag.rx_total);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_TX_TOTAL, diag.tx_total);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_RX_QUEUE_OVERFLOW, diag.rx_queue_overflow);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_TX_QUEUE_OVERFLOW, diag.tx_queue_overflow);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_DISPATCHER_OVERFLOW, diag.dispatcher_queue_overflow);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_DROP_NOT_EXT, diag.dropped_not_ext);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_DROP_WRONG_DST, diag.dropped_wrong_dst);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_DROP_WRONG_TYPE, diag.dropped_wrong_type);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_DROP_WRONG_DLC, diag.dropped_wrong_dlc);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_TX_MAILBOX_TIMEOUT, diag.tx_mailbox_timeout);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_TX_HAL_ERROR, diag.tx_hal_error);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_ERROR_CALLBACK, diag.can_error_callback_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_ERROR_WARNING, diag.error_warning_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_ERROR_PASSIVE, diag.error_passive_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_BUS_OFF, diag.bus_off_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_LAST_HAL_ERROR, diag.last_hal_error);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_LAST_ESR, diag.last_esr);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_APP_QUEUE_OVERFLOW, diag.app_queue_overflow);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_STATE, photometer.state);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_LAST_SCAN_STATUS, photometer.last_scan_status);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_LAST_CAL_STATUS, photometer.last_calibration_status);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_LAST_EXECUTOR_NACK, photometer.last_executor_nack);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_SUPPORTED_WL_MASK, photometer.supported_wavelength_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_VALID_MASK, photometer.calibration_valid_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_RECOMMENDED_MASK,
			photometer.calibration_recommended_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_REQUIRED_MASK, photometer.calibration_required_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_FAILED_MASK, photometer.calibration_failed_mask);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_ADC_UNDERFLOW_MASK, photometer.adc_underflow_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_ADC_OVERFLOW_MASK, photometer.adc_overflow_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_GAIN_LIMIT_MASK, photometer.gain_limit_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_MCP_ERROR_MASK, photometer.mcp_error_mask);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_ADC_ERROR_MASK, photometer.adc_error_mask);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_SCAN_COUNT, photometer.scan_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_COUNT, photometer.calibration_count);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_CAL_FAIL_COUNT, photometer.calibration_fail_count);

	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_LAST_MCP_STATUS, mcp.last_status);
	Dispatcher_SendStatusMetricNext(cmd_code, &seq, CAN_STATUS_PHOTOMETER_LAST_ADC_STATUS, ads.last_status);

	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		Dispatcher_SendStatusMetricNext(cmd_code, &seq,
				(uint16_t)(CAN_STATUS_PHOTOMETER_LAST_ADC_RAW_BASE + i),
				photometer.last_adc_raw[i]);
	}

	for (uint8_t i = 0U; i < PHOTOMETER_CHANNEL_COUNT; i++) {
		Dispatcher_SendStatusMetricNext(cmd_code, &seq,
				(uint16_t)(CAN_STATUS_PHOTOMETER_GAIN_CODE_BASE + i),
				photometer.gain_code[i]);
	}

	CAN_SendDone(cmd_code, PHOTOMETER_ID_DEFAULT);
}

static void Dispatcher_HandleServiceCommand(const ParsedCanCommand_t *parsed)
{
    switch (parsed->cmd_code) {
        case CAN_CMD_SRV_GET_DEVICE_INFO:
            Dispatcher_SendDeviceInfo(parsed->cmd_code);
            break;

        case CAN_CMD_SRV_GET_UID:
            Dispatcher_SendUid(parsed->cmd_code);
            break;

        case CAN_CMD_SRV_GET_STATUS:
            Dispatcher_SendStatus(parsed->cmd_code);
            break;

        case CAN_CMD_SRV_REBOOT: {
            uint16_t key = Dispatcher_ReadLe16(&parsed->data[0]);

            if (key == SRV_MAGIC_REBOOT) {
                CAN_SendDone(parsed->cmd_code, PHOTOMETER_ID_DEFAULT);
                osDelay(100U);
                NVIC_SystemReset();
            } else {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_KEY);
            }
            break;
        }

        case CAN_CMD_SRV_FLASH_COMMIT:
            if (AppConfig_Commit()) {
                CAN_SendDone(parsed->cmd_code, PHOTOMETER_ID_DEFAULT);
            } else {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_FLASH_WRITE);
            }
            break;

        case CAN_CMD_SRV_SET_NODE_ID:
            if (Dispatcher_IsValidNodeId(parsed->device_id)) {
                AppConfig_SetPerformerID(parsed->device_id);
                CAN_SendDone(parsed->cmd_code, parsed->device_id);
            } else {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
            }
            break;

        case CAN_CMD_SRV_FACTORY_RESET: {
            uint16_t key = Dispatcher_ReadLe16(&parsed->data[0]);

            if (key == SRV_MAGIC_FACTORY_RESET) {
                AppConfig_FactoryReset();
                CAN_SendDone(parsed->cmd_code, PHOTOMETER_ID_DEFAULT);
                osDelay(100U);
                NVIC_SystemReset();
            } else {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_KEY);
            }
            break;
        }

        default:
            /*
             * Unknown service command inside the F0xx common range.
             */
            CAN_SendNack(parsed->cmd_code, CAN_ERR_UNKNOWN_CMD);
            break;
    }
}

static void Dispatcher_RoutePhotometerCommand(const ParsedCanCommand_t *parsed)
{
    PhotometerCommand_t command;
    memset(&command, 0, sizeof(command));

    /*
     * Validate executor-local photometer id.
     *
     * Current hardware baseline has one photometer unit on this board, so only
     * PHOTOMETER_ID_DEFAULT is accepted.
     */

    if (parsed->device_id != PHOTOMETER_ID_DEFAULT) {
        CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_DEVICE_ID);
        return;
    }

    /*
     * Convert common parsed CAN payload into the photometer domain command.
     *
     * Dispatcher only maps payload fields and queues the domain request.
     * It does not access ADC, SPI, calibration or photometer hardware.
     */

    command.cmd_code = parsed->cmd_code;
    command.photometer_id = parsed->device_id;

    switch (parsed->cmd_code) {
        case CAN_CMD_PHOTOMETER_SCAN:
            command.wavelength_mask = parsed->data[0];
            command.data_len = 0U;

            if (command.wavelength_mask == 0U) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_PHOTOMETER_CALIBRATE:
            command.flags = parsed->data[0];           /* calibration_type */
            command.wavelength_mask = parsed->data[1];
            command.data_len = 0U;

            if (command.wavelength_mask == 0U) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_PHOTOMETER_GET_WAVELENGTHS:
            command.wavelength_mask = 0U;
            command.data_len = 0U;
            break;

        default:
            CAN_SendNack(parsed->cmd_code, CAN_ERR_UNKNOWN_CMD);
            return;
    }

    /*
     * Hand off to the photometer domain task.
     *
     * If the domain queue is full, this is an application-level overload.
     * We count it and return NACK DEVICE_BUSY after the command was ACKed.
     */

    if (osMessageQueuePut(photometer_queueHandle, &command, 0U, 0U) != osOK) {
        CAN_Diagnostics_RecordAppQueueOverflow();
        CAN_SendNack(parsed->cmd_code, CAN_ERR_DEVICE_BUSY);
    }
}

void app_start_task_dispatcher(void *argument)
{
    ParsedCanCommand_t parsed;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(dispatcher_queueHandle, &parsed, NULL, DISPATCHER_WAIT_MS) != osOK) {
            continue;
        }

        /*
         * Drop unsafe broadcast commands before ACK.
         *
         * Transport has accepted broadcast frames, but dispatcher decides which
         * application commands may actually use broadcast semantics.
         */
        if (!Dispatcher_IsBroadcastAllowed(&parsed)) {
            continue;
        }

        /*
         * ACK valid application command before routing.
         *
         * CAN handler already accepted Extended ID, destination, message type
         * and strict DLC=8. Dispatcher owns application ACK/NACK policy.
         */
        CAN_SendAck(parsed.cmd_code);

        /*
         * Common executor service commands.
         */
        if (Dispatcher_IsServiceCommand(parsed.cmd_code)) {
            Dispatcher_HandleServiceCommand(&parsed);
            continue;
        }

        /*
         * Route supported photometer low-level commands to the domain task.
         */
        if (Dispatcher_IsPhotometerCommand(parsed.cmd_code)) {
            Dispatcher_RoutePhotometerCommand(&parsed);
            continue;
        }

        /*
         * Unknown application command.
         *
         * This is no longer a transport drop: Dispatcher has ACKed the command,
         * so it must close the transaction with NACK.
         */
        CAN_SendNack(parsed.cmd_code, CAN_ERR_UNKNOWN_CMD);
    }
}
