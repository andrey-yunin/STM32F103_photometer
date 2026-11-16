/*
 * task_watchdog.h
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#ifndef INC_TASKS_TASK_WATCHDOG_H_
#define INC_TASKS_TASK_WATCHDOG_H_

#include <stdint.h>

/*
 * Профиль супервизора общий для всех исполнителей DDS-240:
 * проверка раз в 1000 мс, каждый клиент обязан отчитаться
 * за каждый период (допуска по числу пропусков нет).
 */
#define APP_WATCHDOG_SUPERVISOR_PERIOD_MS    1000U

/*
 * Требование к задачам: интервал между вызовами AppWatchdog_Heartbeat
 * не должен превышать 500 мс. Код использует период супервизора;
 * константа фиксирует дисциплину отчёта клиентов.
 */
#define APP_WATCHDOG_TASK_IDLE_TIMEOUT_MS     500U

typedef enum {
	APP_WDG_CLIENT_CAN = 0,
	APP_WDG_CLIENT_DISPATCHER,
	APP_WDG_CLIENT_PHOTOMETER,
	APP_WDG_CLIENT_COUNT
} AppWatchdogClient_t;

void AppWatchdog_Heartbeat(AppWatchdogClient_t client);

void app_start_task_watchdog(void *argument);

#endif /* INC_TASKS_TASK_WATCHDOG_H_ */
