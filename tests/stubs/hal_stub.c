/*
 * hal_stub.c — реализации заглушек HAL для unit-тестов Photometer.
 * Никакой периферии: всё возвращает успех.
 */
#include <stddef.h>

#include "main.h"

CAN_TypeDef can1_regs = {0U, 0U};

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *filter)
{
    (void)hcan;
    (void)filter;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t mask)
{
    (void)hcan;
    (void)mask;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                       const CAN_TxHeaderTypeDef *header,
                                       const uint8_t payload[],
                                       uint32_t *mailbox)
{
    (void)hcan;
    (void)header;
    (void)payload;
    if (mailbox != NULL) {
        *mailbox = 0U;
    }
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    return 3U;
}

uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    return HAL_CAN_ERROR_NONE;
}

HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void) { return HAL_OK; }

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *page_error)
{
    (void)erase;
    if (page_error != NULL) {
        *page_error = 0xFFFFFFFFU;
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint32_t data)
{
    (void)type;
    (void)address;
    (void)data;
    return HAL_OK;
}
