/*
 * app_flash.h
 *
 *  Created on: Jun 9, 2026
 *      Author: andrey
 */

#ifndef INC_APP_FLASH_H_
#define INC_APP_FLASH_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Last 1 KB Flash page for STM32F103C8 64 KB parts.
 *
 * Linker flash region ends at 0x08010000, so this page is reserved for
 * executor runtime configuration and must not be used by application code.
 */
#define APP_CONFIG_FLASH_ADDR    0x0800FC00UL
#define APP_CONFIG_MAGIC         0x50484F54UL  /* "PHOT" */
#define APP_CONFIG_VERSION       0x01U

/*
 * Persistent executor configuration.
 *
 * The checksum is intentionally the last field. The structure size is kept
 * word-aligned because STM32F1 Flash is programmed as 32-bit words.
 */
typedef struct {
    uint32_t magic;
    uint8_t version;
    uint8_t performer_id;
    uint8_t reserved[8];
    uint16_t checksum;
} AppConfig_t;

void AppConfig_Init(void);
/* 96-битный UID MCU (0x1FFFF7E8), 12 байт в порядке памяти. */
void AppConfig_GetMCU_UID(uint8_t *out_uid);
uint32_t AppConfig_GetPerformerID(void);
void AppConfig_SetPerformerID(uint32_t id);
bool AppConfig_Commit(void);
bool AppConfig_FactoryReset(void);

#endif /* INC_APP_FLASH_H_ */
