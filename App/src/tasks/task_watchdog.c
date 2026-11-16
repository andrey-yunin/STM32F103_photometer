/*
 * task_watchdog.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "tasks/task_watchdog.h"

#include "app_safety.h"
#include "cmsis_os.h"
#include "main.h"

#include <stdbool.h>

extern IWDG_HandleTypeDef hiwdg;

static volatile uint32_t s_heartbeats[APP_WDG_CLIENT_COUNT];

void AppWatchdog_Heartbeat(AppWatchdogClient_t client)
{
	if ((uint32_t)client < (uint32_t)APP_WDG_CLIENT_COUNT) {
		s_heartbeats[client]++;
	}
}

static bool AppWatchdog_AllClientsProgressed(
		uint32_t previous[APP_WDG_CLIENT_COUNT])
{
	uint32_t alive_mask = 0U;

	for (uint32_t i = 0U; i < (uint32_t)APP_WDG_CLIENT_COUNT; i++) {
		const uint32_t current = s_heartbeats[i];

		if (current != previous[i]) {
			alive_mask |= (1UL << i);
		}

		previous[i] = current;
	}

	return alive_mask == ((1UL << APP_WDG_CLIENT_COUNT) - 1UL);
}

void app_start_task_watchdog(void *argument)
{
	uint32_t previous[APP_WDG_CLIENT_COUNT] = {0};

	(void)argument;
	HAL_IWDG_Refresh(&hiwdg);

	for (;;) {
		osDelay(APP_WATCHDOG_SUPERVISOR_PERIOD_MS);

		if (AppWatchdog_AllClientsProgressed(previous)) {
			HAL_IWDG_Refresh(&hiwdg);
			continue;
		}

		/*
		 * Терминальный путь общий для всех плат: запрет IRQ,
		 * safe-state, DSB/ISB и ожидание reset по IWDG.
		 * DONE/NACK здесь не синтезируются — транзакцию
		 * закрывает Дирижёр по таймауту.
		 */
		Error_Handler();
	}
}
