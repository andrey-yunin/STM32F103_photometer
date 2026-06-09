/*
 * app_queues.h
 *
 *  Created on: Jun 8, 2026
 *      Author: andrey
 */

#ifndef INC_APP_QUEUES_H_
#define INC_APP_QUEUES_H_

#include "cmsis_os.h"
#include "app_config.h"

extern osMessageQueueId_t can_rx_queueHandle;
extern osMessageQueueId_t can_tx_queueHandle;
extern osMessageQueueId_t dispatcher_queueHandle;
extern osMessageQueueId_t photometer_queueHandle;

extern osThreadId_t task_can_handleHandle;
extern osThreadId_t task_dispatcherHandle;
extern osThreadId_t task_photometerHandle;
extern osThreadId_t task_watchdogHandle;

extern osMutexId_t config_mutexHandle;
extern osMutexId_t spi_mutexHandle;

#endif /* INC_APP_QUEUES_H_ */
