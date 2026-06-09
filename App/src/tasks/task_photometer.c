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

void app_start_task_photometer(void *argument)
{
    PhotometerCommand_t command;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(photometer_queueHandle, &command, NULL, 100U) == osOK) {
            /*
             * Доменный слой фотометра.
             * Позже здесь будет scan/calibration/get wavelengths.
             *
             * Пока аппаратная логика не реализована, закрываем транзакцию NACK,
             * чтобы команда не зависала после ACK от dispatcher.
             */
            CAN_SendNack(command.cmd_code, CAN_ERR_UNKNOWN_CMD);
        }
    }
}
