/*
 * test_config_checksum.c — HOST-тест чистой логики конфигурации.
 *
 * Проверяется: CRC16 (poly 0xA001, init 0xFFFF) по offsetof(checksum),
 * диапазон NodeID 0x50..0x5F и RAM-дефолты AppConfig_LoadDefaults().
 *
 * AppConfig_Init()/Commit()/FactoryReset() не вызываются: они адресуют
 * реальную Flash 0x0800FC00 и на хосте не имеют смысла.
 */
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../App/src/app_flash.c"

osMutexId_t config_mutexHandle;

void Error_Handler(void)
{
    assert(!"Error_Handler() вызван в тесте");
}

static void test_crc_is_deterministic(void)
{
    AppConfig_t a;
    AppConfig_t b;

    memset(&a, 0x5A, sizeof(a));
    memset(&b, 0x5A, sizeof(b));

    assert(AppConfig_CalculateChecksum(&a) == AppConfig_CalculateChecksum(&b));
    printf("  CRC16 детерминирован                               OK\n");
}

static void test_crc_detects_change(void)
{
    AppConfig_t a;
    uint16_t before;

    memset(&a, 0, sizeof(a));
    before = AppConfig_CalculateChecksum(&a);

    a.performer_id ^= 0x01U;
    assert(AppConfig_CalculateChecksum(&a) != before);
    printf("  CRC16 чувствителен к изменению поля                OK\n");
}

static void test_node_id_range(void)
{
    assert(AppConfig_IsValidNodeId(CAN_NODE_ID_MIN) == true);
    assert(AppConfig_IsValidNodeId(CAN_NODE_ID) == true);
    assert(AppConfig_IsValidNodeId(CAN_NODE_ID_MAX) == true);
    assert(AppConfig_IsValidNodeId(CAN_NODE_ID_MIN - 1U) == false);
    assert(AppConfig_IsValidNodeId(CAN_NODE_ID_MAX + 1U) == false);
    assert(AppConfig_IsValidNodeId(0x00U) == false);
    assert(AppConfig_IsValidNodeId(0x10U) == false);
    printf("  диапазон NodeID 0x50..0x5F                         OK\n");
}

static void test_load_defaults(void)
{
    uint8_t i;

    memset(&g_app_config, 0xFF, sizeof(g_app_config));
    AppConfig_LoadDefaults();

    assert(g_app_config.magic == APP_CONFIG_MAGIC);
    assert(g_app_config.magic == 0x55AAEEFFUL);
    assert(g_app_config.performer_id == CAN_NODE_ID);
    for (i = 0U; i < sizeof(g_app_config.reserved); i++) {
        assert(g_app_config.reserved[i] == 0U);
    }
    assert(g_app_config.checksum == AppConfig_CalculateChecksum(&g_app_config));
    printf("  LoadDefaults: magic/performer/reserved/CRC         OK\n");
}

static void test_struct_layout(void)
{
    assert(sizeof(AppConfig_t) == 16U);
    assert(offsetof(AppConfig_t, checksum) == 14U);
    printf("  раскладка AppConfig_t: 16 байт, checksum @14       OK\n");
}

int main(void)
{
    printf("Photometer host test: config checksum and defaults\n");

    test_crc_is_deterministic();
    test_crc_detects_change();
    test_node_id_range();
    test_load_defaults();
    test_struct_layout();

    printf("Config checksum: PASS (5 проверок)\n");
    return 0;
}
