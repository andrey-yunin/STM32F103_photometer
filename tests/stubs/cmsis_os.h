/*
 * cmsis_os.h — хост-заглушка CMSIS-RTOS2 для unit-тестов Photometer.
 * Только те символы, которые нужны тестируемым модулям.
 */
#ifndef CMSIS_OS_STUB_H
#define CMSIS_OS_STUB_H

#include <stdint.h>
#include <stddef.h>

typedef enum {
    osOK = 0,
    osError = -1,
    osErrorTimeout = -2,
    osErrorResource = -3,
    osErrorParameter = -4
} osStatus_t;

typedef void *osMutexId_t;
typedef void *osMessageQueueId_t;
typedef void *osThreadId_t;
typedef void (*osThreadFunc_t)(void *argument);

#define osWaitForever 0xFFFFFFFFU
#define osFlagsWaitAny 0x00000000U
#define osFlagsError   0x80000000U

osStatus_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout);
osStatus_t osMutexRelease(osMutexId_t mutex_id);

osStatus_t osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr,
                             uint8_t msg_prio, uint32_t timeout);
osStatus_t osMessageQueueGet(osMessageQueueId_t mq_id, void *msg_ptr,
                             uint8_t *msg_prio, uint32_t timeout);
uint32_t osMessageQueueGetCount(osMessageQueueId_t mq_id);

osStatus_t osDelay(uint32_t ticks);
uint32_t osKernelGetTickCount(void);
uint32_t osKernelGetTickFreq(void);

uint32_t osThreadFlagsSet(osThreadId_t thread_id, uint32_t flags);
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout);

#endif /* CMSIS_OS_STUB_H */
