/*
 * os_stub.c — заглушки CMSIS-RTOS2 для unit-тестов Photometer.
 *
 * Очереди и мьютексы «всегда успешны»: тесты проверяют чистую логику
 * модулей, а не работу RTOS.
 */
#include "cmsis_os.h"

static uint32_t s_tick = 0U;

osStatus_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout)
{
    (void)mutex_id;
    (void)timeout;
    return osOK;
}

osStatus_t osMutexRelease(osMutexId_t mutex_id)
{
    (void)mutex_id;
    return osOK;
}

osStatus_t osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr,
                             uint8_t msg_prio, uint32_t timeout)
{
    (void)mq_id;
    (void)msg_ptr;
    (void)msg_prio;
    (void)timeout;
    return osOK;
}

osStatus_t osMessageQueueGet(osMessageQueueId_t mq_id, void *msg_ptr,
                             uint8_t *msg_prio, uint32_t timeout)
{
    (void)mq_id;
    (void)msg_ptr;
    (void)msg_prio;
    (void)timeout;
    return osOK;
}

uint32_t osMessageQueueGetCount(osMessageQueueId_t mq_id)
{
    (void)mq_id;
    return 0U;
}

osStatus_t osDelay(uint32_t ticks)
{
    s_tick += ticks;
    return osOK;
}

uint32_t osKernelGetTickCount(void)
{
    return s_tick;
}

uint32_t osKernelGetTickFreq(void)
{
    return 1000U;
}

uint32_t osThreadFlagsSet(osThreadId_t thread_id, uint32_t flags)
{
    (void)thread_id;
    return flags;
}

uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout)
{
    (void)flags;
    (void)options;
    (void)timeout;
    return osFlagsError;
}
