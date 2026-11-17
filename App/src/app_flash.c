/*
 * app_flash.c
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#include "app_flash.h"

#include "app_config.h"   // CAN_NODE_ID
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
    return (id >= CAN_NODE_ID_MIN) && (id <= CAN_NODE_ID_MAX);
}

static void AppConfig_LoadDefaults(void)
{
    memset(&g_app_config, 0, sizeof(g_app_config));

    g_app_config.magic = APP_CONFIG_MAGIC;
    g_app_config.performer_id = CAN_NODE_ID;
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

// --- Уникальный идентификатор MCU ---

/*
 * Читается напрямую из системной области, без HAL: значение неизменно
 * и не требует ни мьютекса, ни периферии.
 */
void AppConfig_GetMCU_UID(uint8_t *out_uid)
{
    const uint8_t *uid_base = (const uint8_t *)0x1FFFF7E8UL;

    if (out_uid == NULL) {
        return;
    }

    memcpy(out_uid, uid_base, 12U);
}

void AppConfig_Init(void)
{
    const AppConfig_t *flash_config = (const AppConfig_t *)APP_CONFIG_FLASH_ADDR;

    /*
     * Без мьютекса консистентность конфигурации не гарантируется,
     * поэтому отказ блокировки это терминальный путь, а не тихий откат.
     */
    if (!AppConfig_Lock()) {
        Error_Handler();
        return;
    }

    /*
     * Load Flash configuration only when magic, checksum and NodeID are all
     * valid. Any mismatch falls back to RAM defaults without writing Flash;
     * persistent repair is explicit through F003 FLASH_COMMIT.
     */
    if ((flash_config->magic == APP_CONFIG_MAGIC) &&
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
    uint32_t id = CAN_NODE_ID;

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

    /* Без успешной разблокировки стирание и запись запрещены. */
    if (HAL_FLASH_Unlock() != HAL_OK) {
        AppConfig_Unlock();
        return false;
    }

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

bool AppConfig_FactoryReset(void)
{
    bool success = false;
    uint32_t page_error = 0U;
    FLASH_EraseInitTypeDef erase = {0};

    if (!AppConfig_Lock()) {
        return false;
    }

    /* Без успешной разблокировки стирание запрещено. */
    if (HAL_FLASH_Unlock() == HAL_OK) {
        erase.TypeErase = FLASH_TYPEERASE_PAGES;
        erase.PageAddress = APP_CONFIG_FLASH_ADDR;
        erase.NbPages = 1U;

        success = (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK);
    }

    /* Ошибка Lock означает, что операция не может считаться успешной. */
    if (HAL_FLASH_Lock() != HAL_OK) {
        success = false;
    }

    /*
     * RAM приводится к заводским значениям только при успешном стирании:
     * иначе RAM и Flash разошлись бы до следующего Commit.
     */
    if (success) {
        AppConfig_LoadDefaults();
    }

    AppConfig_Unlock();

    return success;
}
