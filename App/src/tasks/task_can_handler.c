/*
 * task_can_handler.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_can_handler.h"

#include "app_config.h"
#include "app_flash.h"
#include "app_queues.h"
#include "can_protocol.h"
#include "cmsis_os.h"
#include "main.h"
#include "tasks/task_watchdog.h"

#include <string.h>

extern CAN_HandleTypeDef hcan;

#define CAN_TASK_WAIT_MS          100U
#define CAN_TX_MAILBOX_WAIT_MS    10U

// --- Аппаратные CAN-фильтры ---

/*
 * 32-bit маска: проверяются IDE, адрес получателя (8 бит) и тип сообщения
 * (2 бита). Назначение — отсекать чужие адреса в железе; программная
 * проверка в задаче остаётся вторым рубежом и ведёт счётчики drop.
 */
#define CAN_FILTER_IDE              (1UL << 2)
#define CAN_FILTER_MSGTYPE_DST_MASK (0x03FFUL << 19)

static volatile CanDiagnostics_t g_can_diag;

// --- Параметры восстановления после bus-off ---

/*
 * Профиль тот же, что в общем транспортном слое DDS-240:
 * пауза 100 мс, не более трёх рестартов за окно 10 с.
 * Превышение лимита — терминальный путь (Error_Handler).
 */
#define CAN_BUSOFF_RETRY_DELAY_MS   100U
#define CAN_BUSOFF_WINDOW_MS        10000U
#define CAN_BUSOFF_MAX_RESTARTS     3U

static uint32_t s_busoff_window_tick;
static uint32_t s_busoff_restarts;

// --- Ожидание опустошения TX-тракта перед reset ---

/*
 * Сброс платы допустим только после того, как последний ответ ушёл на шину.
 * Иначе DONE теряется, и Дирижёр остаётся с незавершённой транзакцией.
 */
bool CAN_WaitTxIdle(uint32_t timeout_ms)
{
    const uint32_t start = osKernelGetTickCount();
    const uint32_t timeout_ticks = (timeout_ms * osKernelGetTickFreq()) / 1000U;

    while ((osKernelGetTickCount() - start) < timeout_ticks) {
        if (osMessageQueueGetCount(can_tx_queueHandle) == 0U &&
            HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 3U) {
            return true;
        }
        osDelay(1U);
    }

    return (osMessageQueueGetCount(can_tx_queueHandle) == 0U &&
            HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 3U);
}

/*
 * Queue one outgoing CAN frame for transport TX.
 *
 * All ACK/NACK/DATA/DONE frames must pass through this helper so only
 * task_can_handler owns physical bxCAN mailbox access.
 */
static void CAN_QueueTxFrame(const CanTxFrame_t *tx)
{
    if (osMessageQueuePut(can_tx_queueHandle, tx, 0U, 0U) == osOK) {
        (void)osThreadFlagsSet(task_can_handleHandle, FLAG_CAN_TX);
    } else {
        g_can_diag.tx_queue_overflow++;
    }
}

void CAN_Diagnostics_GetSnapshot(CanDiagnostics_t *out)
{
    if (out == NULL) {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(out, (const void *)&g_can_diag, sizeof(CanDiagnostics_t));
    __set_PRIMASK(primask);
}

void CAN_Diagnostics_RecordRxQueueOverflow(void)
{
    g_can_diag.rx_queue_overflow++;
}

void CAN_Diagnostics_RecordAppQueueOverflow(void)
{
    g_can_diag.app_queue_overflow++;
}

void CAN_Diagnostics_RecordCanError(uint32_t hal_error, uint32_t esr)
{
    g_can_diag.can_error_callback_count++;
    g_can_diag.last_hal_error = hal_error;
    g_can_diag.last_esr = esr;

    if ((esr & CAN_ESR_EWGF) != 0U) {
        g_can_diag.error_warning_count++;
    }

    if ((esr & CAN_ESR_EPVF) != 0U) {
        g_can_diag.error_passive_count++;
    }

    if ((esr & CAN_ESR_BOFF) != 0U) {
        g_can_diag.bus_off_count++;
    }
}

/*
 * Send positive command acknowledgment.
 *
 * ACK means the Dispatcher accepted a valid low-level command for processing.
 * It does not mean the command has completed; completion is reported by DONE.
 */
void CAN_SendAck(uint16_t cmd_code)
{
    CanTxFrame_t tx;
    uint8_t src_addr = (uint8_t)AppConfig_GetPerformerID();

    memset(&tx, 0, sizeof(tx));

    tx.header.ExtId = CAN_BUILD_ID(CAN_PRIORITY_NORMAL,
                                   CAN_MSG_TYPE_ACK,
                                   CAN_ADDR_CONDUCTOR,
                                   src_addr);
    tx.header.IDE = CAN_ID_EXT;
    tx.header.RTR = CAN_RTR_DATA;
    tx.header.DLC = CAN_FRAME_DLC;

    tx.data[0] = (uint8_t)(cmd_code & 0xFFU);
    tx.data[1] = (uint8_t)((cmd_code >> 8) & 0xFFU);

    CAN_QueueTxFrame(&tx);
}

/*
 * Send negative command result.
 *
 * NACK is used after a command reached Dispatcher/domain logic but cannot be
 * accepted or completed. Transport drops are not reported with NACK.
 */
void CAN_SendNack(uint16_t cmd_code, uint16_t error_code)
{
    CanTxFrame_t tx;
    uint8_t src_addr = (uint8_t)AppConfig_GetPerformerID();

    memset(&tx, 0, sizeof(tx));

    tx.header.ExtId = CAN_BUILD_ID(CAN_PRIORITY_NORMAL,
                                   CAN_MSG_TYPE_NACK,
                                   CAN_ADDR_CONDUCTOR,
                                   src_addr);

    tx.header.IDE = CAN_ID_EXT;
    tx.header.RTR = CAN_RTR_DATA;
    tx.header.DLC = CAN_FRAME_DLC;

    tx.data[0] = (uint8_t)(cmd_code & 0xFFU);
    tx.data[1] = (uint8_t)((cmd_code >> 8) & 0xFFU);
    tx.data[2] = (uint8_t)(error_code & 0xFFU);
    tx.data[3] = (uint8_t)((error_code >> 8) & 0xFFU);

    CAN_QueueTxFrame(&tx);
}

/*
 * Send command completion.
 *
 * DONE means the low-level executor command reached its defined postcondition.
 * Byte 3 carries the command's executor-local target id. For service commands
 * this is normally 0; for Photometer domain commands it is wavelength_channel.
 */
void CAN_SendDone(uint16_t cmd_code, uint8_t target_id)
{
    CanTxFrame_t tx;
    uint8_t src_addr = (uint8_t)AppConfig_GetPerformerID();

    memset(&tx, 0, sizeof(tx));

    tx.header.ExtId = CAN_BUILD_ID(CAN_PRIORITY_NORMAL,
                                   CAN_MSG_TYPE_DATA_DONE_LOG,
                                   CAN_ADDR_CONDUCTOR,
                                   src_addr);
    tx.header.IDE = CAN_ID_EXT;
    tx.header.RTR = CAN_RTR_DATA;
    tx.header.DLC = CAN_FRAME_DLC;

    tx.data[0] = CAN_SUB_TYPE_DONE;
    tx.data[1] = (uint8_t)(cmd_code & 0xFFU);
    tx.data[2] = (uint8_t)((cmd_code >> 8) & 0xFFU);
    tx.data[3] = target_id;

    CAN_QueueTxFrame(&tx);
}

/*
 * Send one DATA frame for the active command transaction.
 *
 * cmd_code is not encoded into DATA payload because DATA frames have only
 * six command-defined payload bytes. It is kept in the API to make DATA
 * helpers command-scoped like ACK/NACK/DONE and to preserve the common
 * executor transaction model: ACK cmd -> DATA... -> DONE/NACK cmd.
 */
void CAN_SendData(uint16_t cmd_code,
                  uint8_t sequence_info,
                  const uint8_t *data,
                  uint8_t len)
{
    CanTxFrame_t tx;
    uint8_t copy_len = len;
    uint8_t src_addr = (uint8_t)AppConfig_GetPerformerID();

    (void)cmd_code;

    memset(&tx, 0, sizeof(tx));

    if (copy_len > CAN_DATA_PAYLOAD_MAX) {
        copy_len = CAN_DATA_PAYLOAD_MAX;
    }

    tx.header.ExtId = CAN_BUILD_ID(CAN_PRIORITY_NORMAL,
                                   CAN_MSG_TYPE_DATA_DONE_LOG,
                                   CAN_ADDR_CONDUCTOR,
                                   src_addr);
    tx.header.IDE = CAN_ID_EXT;
    tx.header.RTR = CAN_RTR_DATA;
    tx.header.DLC = CAN_FRAME_DLC;

    tx.data[0] = CAN_SUB_TYPE_DATA;
    tx.data[1] = sequence_info;

    if (data != NULL) {
        memcpy(&tx.data[2], data, copy_len);
    }

    CAN_QueueTxFrame(&tx);
}

// --- Аппаратный фильтр приёмника ---

/*
 * Приём только расширенных кадров на FIFO0.
 * NodeID, тип сообщения, DLC и код команды проверяются программно,
 * чтобы транспорт вёл себя как общий слой DDS-240.
 * Вызывается при старте задачи и после восстановления после bus-off.
 */
static void CAN_ConfigureFilterBank(uint8_t bank, uint8_t dst_addr,
                                   uint8_t msg_type)
{
    CAN_FilterTypeDef filter = {0};
    const uint32_t exid = CAN_BUILD_ID(0U, msg_type, dst_addr, 0U);
    const uint32_t id = (exid << 3) | CAN_FILTER_IDE;
    const uint32_t mask = CAN_FILTER_MSGTYPE_DST_MASK | CAN_FILTER_IDE;

    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint16_t)(id >> 16);
    filter.FilterIdLow = (uint16_t)(id & 0xFFFFU);
    filter.FilterMaskIdHigh = (uint16_t)(mask >> 16);
    filter.FilterMaskIdLow = (uint16_t)(mask & 0xFFFFU);
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) {
        Error_Handler();
    }
}

/*
 * bank0 — команды broadcast (dst = 0x00), bank1 — команды на свой NodeID.
 * Второй банк нужен, чтобы смена NodeID по F005 применялась без перезагрузки.
 */
static void CAN_ConfigureAllFilters(void)
{
    CAN_ConfigureFilterBank(0U, CAN_ADDR_BROADCAST, CAN_MSG_TYPE_COMMAND);
    CAN_ConfigureFilterBank(1U, (uint8_t)AppConfig_GetPerformerID(),
                            CAN_MSG_TYPE_COMMAND);
}

void CAN_UpdateDirectFilter(uint8_t device_id)
{
    CAN_ConfigureFilterBank(1U, device_id, CAN_MSG_TYPE_COMMAND);
}

// --- Восстановление после bus-off ---

/*
 * Выполняется только из task context по флагу FLAG_CAN_BUSOFF.
 * Фильтр восстанавливается до Start, нотификации — после Start.
 */
static void CAN_RecoverFromBusOff(void)
{
    const uint32_t now = osKernelGetTickCount();

    if ((now - s_busoff_window_tick) > pdMS_TO_TICKS(CAN_BUSOFF_WINDOW_MS)) {
        s_busoff_window_tick = now;
        s_busoff_restarts = 0U;
    }

    if (++s_busoff_restarts > CAN_BUSOFF_MAX_RESTARTS) {
        Error_Handler();
    }

    osDelay(CAN_BUSOFF_RETRY_DELAY_MS);
    AppWatchdog_Heartbeat(APP_WDG_CLIENT_CAN);

    if (HAL_CAN_Stop(&hcan) != HAL_OK) {
        Error_Handler();
    }

    CAN_ConfigureAllFilters();

    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(&hcan,
                                     CAN_IT_RX_FIFO0_MSG_PENDING |
                                     CAN_IT_RX_FIFO0_FULL |
                                     CAN_IT_RX_FIFO0_OVERRUN |
                                     CAN_IT_ERROR_WARNING |
                                     CAN_IT_ERROR_PASSIVE |
                                     CAN_IT_BUSOFF |
                                     CAN_IT_LAST_ERROR_CODE |
                                     CAN_IT_ERROR) != HAL_OK) {
        Error_Handler();
    }
}

/*
 * Проверка кадра по транспортному профилю исполнителя
 * (DDS-240_ECOSYSTEM_STANDARD §2.2): IDE -> RTR -> DLC -> msg_type ->
 * src == Conductor -> dst. Разбор прекращается на первом нарушении.
 *
 * RTR-кадры и кадры с чужим источником отбрасываются без счётчиков:
 * набор метрик F007 (18 полей) этим не расширяется.
 */
static bool CAN_IsAcceptedCommand(const CanRxFrame_t *rx_frame)
{
    uint8_t destination;
    uint8_t source;
    uint8_t node_id;

    if (rx_frame == NULL) {
        return false;
    }

    if (rx_frame->header.IDE != CAN_ID_EXT) {
        g_can_diag.dropped_not_ext++;
        return false;
    }

    if (rx_frame->header.RTR != CAN_RTR_DATA) {
        return false;
    }

    if (rx_frame->header.DLC != CAN_FRAME_DLC) {
        g_can_diag.dropped_wrong_dlc++;
        return false;
    }

    if (CAN_GET_MSG_TYPE(rx_frame->header.ExtId) != CAN_MSG_TYPE_COMMAND) {
        g_can_diag.dropped_wrong_type++;
        return false;
    }

    destination = CAN_GET_DST_ADDR(rx_frame->header.ExtId);
    source = CAN_GET_SRC_ADDR(rx_frame->header.ExtId);
    node_id = (uint8_t)AppConfig_GetPerformerID();

    if (source != CAN_ADDR_CONDUCTOR) {
        return false;
    }

    if ((destination != node_id) && (destination != CAN_ADDR_BROADCAST)) {
        g_can_diag.dropped_wrong_dst++;
        return false;
    }

    return true;
}

/*
 * Разбор принятого командного кадра.
 *
 * Байты 0..1 — код команды (LE), байт 2 — исполнительный target/channel id,
 * байты 3..7 — полезная нагрузка команды.
 */
static void CAN_ParseCommand(const CanRxFrame_t *rx_frame,
                             ParsedCanCommand_t *parsed_command)
{
    memset(parsed_command, 0, sizeof(*parsed_command));

    parsed_command->cmd_code = (uint16_t)rx_frame->data[0] |
                               ((uint16_t)rx_frame->data[1] << 8);
    parsed_command->device_id = rx_frame->data[2];
    parsed_command->src_addr = CAN_GET_SRC_ADDR(rx_frame->header.ExtId);
    parsed_command->dst_addr = CAN_GET_DST_ADDR(rx_frame->header.ExtId);
    parsed_command->data_len = 5U;

    for (uint8_t i = 0U; i < parsed_command->data_len; i++) {
        parsed_command->data[i] = rx_frame->data[3U + i];
    }
}

void app_start_task_can_handler(void *argument)
{
    CanRxFrame_t rx_frame;
    CanTxFrame_t tx_frame;
    uint32_t tx_mailbox;

    (void)argument;

    // --- Аппаратный фильтр приёмника ---
    CAN_ConfigureAllFilters();

    /*
     * Start CAN and enable RX/error notifications.
     *
     * RX_FIFO0_MSG_PENDING is the normal receive path.
     * Error notifications are used only for diagnostics counters exposed later
     * through GET_STATUS.
     */
    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(&hcan,
                                     CAN_IT_RX_FIFO0_MSG_PENDING |
                                     CAN_IT_RX_FIFO0_FULL |
                                     CAN_IT_RX_FIFO0_OVERRUN |
                                     CAN_IT_ERROR_WARNING |
                                     CAN_IT_ERROR_PASSIVE |
                                     CAN_IT_BUSOFF |
                                     CAN_IT_LAST_ERROR_CODE |
                                     CAN_IT_ERROR) != HAL_OK) {
        Error_Handler();
    }

    for (;;) {
        uint32_t flags = osThreadFlagsWait(FLAG_CAN_RX | FLAG_CAN_TX | FLAG_CAN_BUSOFF,
                                           osFlagsWaitAny,
                                           CAN_TASK_WAIT_MS);

        AppWatchdog_Heartbeat(APP_WDG_CLIENT_CAN);

        if ((flags & osFlagsError) != 0U) {
            continue;
        }

        /*
         * Bus-off обрабатывается первым: пока шина в bus-off, приём и передача
         * бессмысленны, поэтому восстановление идёт до разбора RX/TX.
         */
        if ((flags & FLAG_CAN_BUSOFF) != 0U) {
            CAN_RecoverFromBusOff();
        }

        /*
         * Process RX frames outside IRQ context.
         *
         * The ISR only moves raw frames into can_rx_queue. All transport
         * validation happens here in task context.
         */
        if ((flags & FLAG_CAN_RX) != 0U) {
            while (osMessageQueueGet(can_rx_queueHandle, &rx_frame, NULL, 0U) == osOK) {
                /*
                 * Apply common executor transport drops.
                 *
                 * The ISR only moves raw frames into can_rx_queue; all transport
                 * validation happens here in task context. Dispatcher owns
                 * ACK/NACK policy, so CAN handler must not send application
                 * responses here.
                 */
                if (!CAN_IsAcceptedCommand(&rx_frame)) {
                    continue;
                }

                ParsedCanCommand_t parsed;
                CAN_ParseCommand(&rx_frame, &parsed);

                if (osMessageQueuePut(dispatcher_queueHandle, &parsed, 0U, 0U) == osOK) {
                    g_can_diag.rx_total++;
                } else {
                    g_can_diag.dispatcher_queue_overflow++;
                }
            }
        }

        /*
         * Drain queued TX frames.
         *
         * All outgoing ACK/NACK/DATA/DONE frames must pass through can_tx_queue
         * so bxCAN mailbox access is centralized in one task.
         */
        if ((flags & FLAG_CAN_TX) != 0U) {
            while (osMessageQueueGet(can_tx_queueHandle, &tx_frame, NULL, 0U) == osOK) {
                /*
                 * Mailbox guard.
                 *
                 * Wait only a short bounded time for a free TX mailbox. If none
                 * appears, drop the frame and count it; blocking here would
                 * stall CAN transport.
                 */
                uint32_t start_tick = osKernelGetTickCount();

                while ((HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) &&
                       ((osKernelGetTickCount() - start_tick) < CAN_TX_MAILBOX_WAIT_MS)) {
                    osDelay(1U);
                }

                if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
                    g_can_diag.tx_mailbox_timeout++;
                    continue;
                }

                if (HAL_CAN_AddTxMessage(&hcan,
                                         &tx_frame.header,
                                         tx_frame.data,
                                         &tx_mailbox) == HAL_OK) {
                    g_can_diag.tx_total++;
                } else {
                    g_can_diag.tx_hal_error++;
                    g_can_diag.last_hal_error = HAL_CAN_GetError(&hcan);
                    g_can_diag.last_esr = hcan.Instance->ESR;
                }
            }
        }
    }
}
