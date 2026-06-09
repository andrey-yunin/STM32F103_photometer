/*
 * task_watchdog.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_watchdog.h"

#include "cmsis_os.h"

void app_start_task_watchdog(void *argument)
{
    (void)argument;

    for (;;) {
        /*
         * Пока IWDG не включен.
         * Позже здесь будет heartbeat supervisor по эталону исполнителей.
         */
        osDelay(100U);
    }
}
