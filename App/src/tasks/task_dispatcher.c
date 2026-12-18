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
#include "app_safety.h"
#include "app_queues.h"
#include "can_protocol.h"
#include "cmsis_os.h"
#include "main.h"
#include "tasks/task_can_handler.h"
#include "tasks/task_watchdog.h"
#include <string.h>

#define DISPATCHER_WAIT_MS    100U
#define DISPATCHER_RESET_TX_TIMEOUT_MS 100U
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
            (cmd_code == CAN_CMD_PHOTOMETER_GET_WAVELENGTH) ||
            (cmd_code == CAN_CMD_PHOTOMETER_SCAN_CHANNELS);
}

/*
 * Photometer service-plane command that still needs the domain task.
 *
 * SET_GAIN writes the MCP over SPI, which is photometer hardware, so the
 * dispatcher must not perform it inline. It is routed to the photometer task
 * exactly like a domain command, but it lives in the 0xF4xx service namespace
 * because it overrides the executor's own gain-calibration decision.
 */
static bool Dispatcher_IsPhotometerServiceCommand(uint16_t cmd_code)
{
    return cmd_code == CAN_CMD_SRV_PHOTOMETER_SET_GAIN;
}

static bool Dispatcher_IsZeroFilled(const uint8_t *data, uint8_t len)
{
    if (data == NULL) {
        return false;
    }

    for (uint8_t i = 0U; i < len; i++) {
        if (data[i] != 0U) {
            return false;
        }
    }

    return true;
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
    return (node_id >= CAN_NODE_ID_MIN) && (node_id <= CAN_NODE_ID_MAX);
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

static void Dispatcher_SendStatusMetric(uint16_t cmd_code,
                                        uint16_t metric_id,
                                        uint32_t value)
{
	uint8_t data[CAN_DATA_PAYLOAD_MAX];

	/*
	 * F007 GET_STATUS DATA payload:
	 * bytes 0..1: metric_id, uint16 little-endian;
	 * bytes 2..5: value, uint32 little-endian.
	 *
	 * Every metric is an independent DATA element. The common executor
	 * contract uses the EOT marker 0x80 for each metric; metric_id carries
	 * the ordering. An incrementing stream index makes the Conductor reject
	 * the whole F007 response as out of sequence.
	 */
	data[0] = (uint8_t)(metric_id & 0xFFU);
	data[1] = (uint8_t)((metric_id >> 8) & 0xFFU);
	Dispatcher_WriteLe32(&data[2], value);

	CAN_SendData(cmd_code, CAN_DATA_SEQ_EOT_MASK, data, sizeof(data));
}

static void Dispatcher_SendDeviceInfo(uint16_t cmd_code)
{
    uint8_t uid[DISPATCHER_UID_LEN];
    uint8_t data[CAN_DATA_PAYLOAD_MAX];

    AppConfig_GetMCU_UID(uid);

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
    AppConfig_GetMCU_UID(uid);

    memcpy(data, &uid[0], sizeof(data));
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(0U, false), data, sizeof(data));

    memcpy(data, &uid[6], sizeof(data));
    CAN_SendData(cmd_code, Dispatcher_MakeSequence(1U, true), data, sizeof(data));

    CAN_SendDone(cmd_code, PHOTOMETER_ID_DEFAULT);
}

static void Dispatcher_SendStatus(uint16_t cmd_code)
{
	CanDiagnostics_t diag;

	/*
	 * Snapshot once so all metric DATA frames describe one diagnostics state.
	 */
	CAN_Diagnostics_GetSnapshot(&diag);

	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_RX_TOTAL, diag.rx_total);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_TX_TOTAL, diag.tx_total);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_RX_QUEUE_OVERFLOW, diag.rx_queue_overflow);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_TX_QUEUE_OVERFLOW, diag.tx_queue_overflow);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_DISPATCHER_OVERFLOW, diag.dispatcher_queue_overflow);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_DROP_NOT_EXT, diag.dropped_not_ext);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_DROP_WRONG_DST, diag.dropped_wrong_dst);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_DROP_WRONG_TYPE, diag.dropped_wrong_type);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_DROP_WRONG_DLC, diag.dropped_wrong_dlc);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_TX_MAILBOX_TIMEOUT, diag.tx_mailbox_timeout);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_TX_HAL_ERROR, diag.tx_hal_error);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_ERROR_CALLBACK, diag.can_error_callback_count);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_ERROR_WARNING, diag.error_warning_count);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_ERROR_PASSIVE, diag.error_passive_count);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_BUS_OFF, diag.bus_off_count);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_LAST_HAL_ERROR, diag.last_hal_error);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_LAST_ESR, diag.last_esr);
	Dispatcher_SendStatusMetric(cmd_code, CAN_STATUS_APP_QUEUE_OVERFLOW, diag.app_queue_overflow);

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
                /*
                 * Латч ставится до ответа: после него новые команды
                 * получают NACK DEVICE_BUSY, а выходы уже в safe-state.
                 */
                AppSafety_PrepareReset();
                CAN_SendDone(parsed->cmd_code, PHOTOMETER_ID_DEFAULT);
                (void)CAN_WaitTxIdle(DISPATCHER_RESET_TX_TIMEOUT_MS);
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
                /* Новый адрес должен приниматься железом до подтверждения. */
                CAN_UpdateDirectFilter((uint8_t)parsed->device_id);
                CAN_SendDone(parsed->cmd_code, parsed->device_id);
            } else {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
            }
            break;

        case CAN_CMD_SRV_FACTORY_RESET: {
            uint16_t key = Dispatcher_ReadLe16(&parsed->data[0]);

            if (key == SRV_MAGIC_FACTORY_RESET) {
                /*
                 * Reset-путь един для F002 и F006: сначала латч и safe-state,
                 * затем стирание конфигурации, ответ и опустошение TX.
                 */
                AppSafety_PrepareReset();

                /*
                 * Reset только после успешного стирания: иначе DONE
                 * подтверждал бы операцию, которой не было.
                 */
                if (AppConfig_FactoryReset()) {
                    CAN_SendDone(parsed->cmd_code, PHOTOMETER_ID_DEFAULT);
                    (void)CAN_WaitTxIdle(DISPATCHER_RESET_TX_TIMEOUT_MS);
                    NVIC_SystemReset();
                } else {
                    CAN_SendNack(parsed->cmd_code, CAN_ERR_FLASH_WRITE);
                }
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
     * Validate executor-local wavelength channel.
     * The board itself is selected by CAN NodeID 0x50; payload byte 2 selects
     * the photometer wavelength resource according to the ecosystem rule used
     * by other executors for motor/pump/sensor channels.
     */

    if (parsed->device_id >= PHOTOMETER_CHANNEL_COUNT) {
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
    command.wavelength_channel = parsed->device_id;

    switch (parsed->cmd_code) {
        case CAN_CMD_PHOTOMETER_SCAN:
            command.data_len = 0U;

            if (!Dispatcher_IsZeroFilled(parsed->data, parsed->data_len)) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_PHOTOMETER_CALIBRATE:
            command.calibration_type = parsed->data[0];
            command.data_len = 0U;

            if ((parsed->data_len < 1U) ||
                    (command.calibration_type > 1U) ||
                    !Dispatcher_IsZeroFilled(&parsed->data[1], (uint8_t)(parsed->data_len - 1U))) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_PHOTOMETER_GET_WAVELENGTH:
            command.data_len = 0U;
            if (!Dispatcher_IsZeroFilled(parsed->data, parsed->data_len)) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_PHOTOMETER_SCAN_CHANNELS:
            /*
             * 0x0404 has no channel selector: byte 2 must be zero, otherwise
             * the caller confused it with 0x0401. The domain task scans every
             * supported channel except 0.
             */
            if (parsed->device_id != 0U) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            command.data_len = 0U;
            if (!Dispatcher_IsZeroFilled(parsed->data, parsed->data_len)) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
            break;

        case CAN_CMD_SRV_PHOTOMETER_SET_GAIN:
            command.gain_code = parsed->data[0];
            command.data_len = 0U;

            if ((parsed->data_len < 1U) ||
                    !Dispatcher_IsZeroFilled(&parsed->data[1],
                            (uint8_t)(parsed->data_len - 1U))) {
                CAN_SendNack(parsed->cmd_code, CAN_ERR_INVALID_PARAM);
                return;
            }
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
		AppWatchdog_Heartbeat(APP_WDG_CLIENT_DISPATCHER);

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
         * После взвода латча плата готовится к reset: команды не принимаются.
         * ACK уже отправлен, поэтому транзакция закрывается NACK DEVICE_BUSY.
         */
        if (AppSafety_IsResetPending()) {
            CAN_SendNack(parsed.cmd_code, CAN_ERR_DEVICE_BUSY);
            continue;
        }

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
        if (Dispatcher_IsPhotometerCommand(parsed.cmd_code) ||
                Dispatcher_IsPhotometerServiceCommand(parsed.cmd_code)) {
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
