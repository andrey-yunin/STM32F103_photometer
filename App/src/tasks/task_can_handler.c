/*
 * task_can_handler.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_can_handler.h"

#include "app_config.h"
#include "cmsis_os.h"
#include "main.h"

#include <string.h>

static volatile CanDiagnostics_t g_can_diag;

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
}

void app_start_task_can_handler(void *argument)
{
    (void)argument;

    for (;;) {
        /*
         * Общий executor layer.
         * Позже здесь будет bxCAN RX/TX path:
         * can_rx_queue -> dispatcher_queue, can_tx_queue -> HAL_CAN_AddTxMessage.
         */
        (void)osThreadFlagsWait(FLAG_CAN_RX | FLAG_CAN_TX, osFlagsWaitAny, 10U);
    }
}
