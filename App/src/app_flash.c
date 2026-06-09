/*
 * app_flash.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "app_flash.h"

#include "can_protocol.h"
#include "cmsis_os.h"
#include "main.h"

#include <stddef.h>
#include <string.h>

extern osMutexId_t config_mutexHandle;

static AppConfig_t g_app_config;

static uint16_t AppConfig_CalculateChecksum(const AppConfig_t *config)
{
    uint16_t crc = 0xFFFFU;
    const uint8_t *data = (const uint8_t *)config;
    const uint32_t len = (uint32_t)offsetof(AppConfig_t, checksum);

    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];

        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (crc >> 1) ^ 0xA001U;
            } else {
                crc >>= 1;
            }
        }
    }

    return crc;
}

static bool AppConfig_IsValidNodeId(uint32_t id)
{
    return (id >= CAN_DYNAMIC_NODE_ID_MIN) &&
           (id <= CAN_DYNAMIC_NODE_ID_MAX) &&
           (id != CAN_ADDR_CONDUCTOR);
}

static void AppConfig_LoadDefaults(void)
{
    memset(&g_app_config, 0, sizeof(g_app_config));

    g_app_config.magic = APP_CONFIG_MAGIC;
    g_app_config.version = APP_CONFIG_VERSION;
    g_app_config.performer_id = CAN_ADDR_PHOTOMETER_BOARD;
    g_app_config.checksum = AppConfig_CalculateChecksum(&g_app_config);
}

static bool AppConfig_Lock(void)
{
    if (config_mutexHandle == NULL) {
        return false;
    }

    return osMutexAcquire(config_mutexHandle, osWaitForever) == osOK;
}

static void AppConfig_Unlock(void)
{
    (void)osMutexRelease(config_mutexHandle);
}

void AppConfig_Init(void)
{
    const AppConfig_t *flash_config = (const AppConfig_t *)APP_CONFIG_FLASH_ADDR;

    if (!AppConfig_Lock()) {
        AppConfig_LoadDefaults();
        return;
    }

    /*
     * Load Flash configuration only when magic, version, checksum and NodeID
     * are all valid. Any mismatch falls back to RAM defaults without writing
     * Flash; persistent repair is explicit through F003 FLASH_COMMIT.
     */
    if ((flash_config->magic == APP_CONFIG_MAGIC) &&
        (flash_config->version == APP_CONFIG_VERSION) &&
        (flash_config->checksum == AppConfig_CalculateChecksum(flash_config)) &&
        AppConfig_IsValidNodeId(flash_config->performer_id)) {
        memcpy(&g_app_config, flash_config, sizeof(g_app_config));
    } else {
        AppConfig_LoadDefaults();
    }

    AppConfig_Unlock();
}

uint32_t AppConfig_GetPerformerID(void)
{
    uint32_t id = CAN_ADDR_PHOTOMETER_BOARD;

    if (AppConfig_Lock()) {
        id = g_app_config.performer_id;
        AppConfig_Unlock();
    }

    return id;
}

void AppConfig_SetPerformerID(uint32_t id)
{
    if (!AppConfig_IsValidNodeId(id)) {
        return;
    }

    if (AppConfig_Lock()) {
        g_app_config.performer_id = (uint8_t)id;
        g_app_config.checksum = AppConfig_CalculateChecksum(&g_app_config);
        AppConfig_Unlock();
    }
}

bool AppConfig_Commit(void)
{
    bool success = false;
    HAL_StatusTypeDef status = HAL_ERROR;
    uint32_t page_error = 0U;
    FLASH_EraseInitTypeDef erase = {0};

    if (!AppConfig_Lock()) {
        return false;
    }

    g_app_config.checksum = AppConfig_CalculateChecksum(&g_app_config);

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = APP_CONFIG_FLASH_ADDR;
    erase.NbPages = 1U;

    status = HAL_FLASHEx_Erase(&erase, &page_error);

    if (status == HAL_OK) {
        uint32_t addr = APP_CONFIG_FLASH_ADDR;
        const uint32_t *word = (const uint32_t *)&g_app_config;

        for (uint32_t offset = 0U; offset < sizeof(g_app_config); offset += sizeof(uint32_t)) {
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, *word);

            if (status != HAL_OK) {
                break;
            }

            addr += sizeof(uint32_t);
            word++;
        }
    }

    HAL_FLASH_Lock();

    success = (status == HAL_OK);
    AppConfig_Unlock();

    return success;
}

void AppConfig_FactoryReset(void)
{
    uint32_t page_error = 0U;
    FLASH_EraseInitTypeDef erase = {0};

    if (!AppConfig_Lock()) {
        return;
    }

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = APP_CONFIG_FLASH_ADDR;
    erase.NbPages = 1U;

    (void)HAL_FLASHEx_Erase(&erase, &page_error);
    HAL_FLASH_Lock();

    AppConfig_LoadDefaults();
    AppConfig_Unlock();
}
