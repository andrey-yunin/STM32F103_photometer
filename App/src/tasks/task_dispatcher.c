/*
 * task_dispatcher.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_dispatcher.h"

#include "app_config.h"
#include "app_queues.h"
#include "cmsis_os.h"

void app_start_task_dispatcher(void *argument)
{
    ParsedCanCommand_t parsed;

    (void)argument;

    for (;;) {
        if (osMessageQueueGet(dispatcher_queueHandle, &parsed, NULL, 100U) == osOK) {
            /*
             * Общий executor layer.
             * Позже здесь будет ACK/NACK/service/domain routing.
             */
            (void)parsed;
        }
    }
}
