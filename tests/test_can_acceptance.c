/*
 * test_can_acceptance.c — HOST-тест канонического порядка приёма CAN.
 *
 * Проверяется ровно то, что задаёт DDS-240_ECOSYSTEM_STANDARD §2.2:
 *   IDE -> RTR -> DLC -> msg_type -> src == 0x10 -> dst
 * и правило «RTR и src отбрасываются без инкремента DROP-счётчиков».
 *
 * Модуль подключается через #include, чтобы видеть статические функции
 * CAN_IsAcceptedCommand()/CAN_ParseCommand() и структуру g_can_diag.
 *
 * Сборка: см. run_tests.sh
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../App/src/tasks/task_can_handler.c"

/* --- Заглушки окружения, которое в прошивке даёт main.c --- */
CAN_HandleTypeDef hcan = { &can1_regs, HAL_CAN_ERROR_NONE };

osMessageQueueId_t can_rx_queueHandle;
osMessageQueueId_t can_tx_queueHandle;
osMessageQueueId_t dispatcher_queueHandle;
osMessageQueueId_t photometer_queueHandle;
osThreadId_t task_can_handleHandle;
osMutexId_t config_mutexHandle;
osMutexId_t spi_mutexHandle;

static uint32_t s_node_id = CAN_NODE_ID;

uint32_t AppConfig_GetPerformerID(void)
{
    return s_node_id;
}

void AppWatchdog_Heartbeat(AppWatchdogClient_t client)
{
    (void)client;
}

void Error_Handler(void)
{
    /* Тесты не должны доходить до терминального пути. */
    assert(!"Error_Handler() вызван в тесте");
}

/* ------------------------------------------------------------------ */

static CanRxFrame_t make_frame(uint32_t ide, uint32_t rtr, uint32_t dlc,
                               uint32_t msg_type, uint8_t dst, uint8_t src)
{
    CanRxFrame_t frame;

    memset(&frame, 0, sizeof(frame));
    frame.header.IDE = ide;
    frame.header.RTR = rtr;
    frame.header.DLC = dlc;
    frame.header.ExtId = CAN_BUILD_ID(CAN_PRIORITY_NORMAL, msg_type, dst, src);
    return frame;
}

static CanRxFrame_t valid_frame(uint8_t dst, uint8_t src)
{
    return make_frame(CAN_ID_EXT, CAN_RTR_DATA, CAN_FRAME_DLC,
                      CAN_MSG_TYPE_COMMAND, dst, src);
}

static void test_accepts_valid_frame(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR);

    assert(CAN_IsAcceptedCommand(&frame) == true);
    printf("  принимается: валидный кадр на свой адрес           OK\n");
}

static void test_accepts_broadcast(void)
{
    CanRxFrame_t frame = valid_frame(CAN_ADDR_BROADCAST, CAN_ADDR_CONDUCTOR);

    assert(CAN_IsAcceptedCommand(&frame) == true);
    printf("  принимается: валидный кадр на broadcast            OK\n");
}

static void test_rejects_standard_id(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR);
    uint32_t before = g_can_diag.dropped_not_ext;

    frame.header.IDE = 0U; /* CAN_ID_STD */
    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_not_ext == before + 1U);
    printf("  отбрасывается: Standard ID, счётчик растёт         OK\n");
}

static void test_rejects_remote_without_counter(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR);
    CanDiagnostics_t before = g_can_diag;

    frame.header.RTR = CAN_RTR_REMOTE;
    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_not_ext == before.dropped_not_ext);
    assert(g_can_diag.dropped_wrong_dlc == before.dropped_wrong_dlc);
    assert(g_can_diag.dropped_wrong_type == before.dropped_wrong_type);
    assert(g_can_diag.dropped_wrong_dst == before.dropped_wrong_dst);
    printf("  отбрасывается: remote-кадр, счётчики не растут      OK\n");
}

static void test_rejects_wrong_dlc(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR);
    uint32_t before = g_can_diag.dropped_wrong_dlc;

    frame.header.DLC = CAN_FRAME_DLC - 1U;
    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_wrong_dlc == before + 1U);
    printf("  отбрасывается: DLC != 8, счётчик растёт            OK\n");
}

static void test_rejects_wrong_msg_type(void)
{
    CanRxFrame_t frame = make_frame(CAN_ID_EXT, CAN_RTR_DATA, CAN_FRAME_DLC,
                                    CAN_MSG_TYPE_NACK, CAN_NODE_ID, CAN_ADDR_CONDUCTOR);
    uint32_t before = g_can_diag.dropped_wrong_type;

    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_wrong_type == before + 1U);
    printf("  отбрасывается: msg_type != COMMAND, счётчик растёт  OK\n");
}

static void test_rejects_foreign_source_without_counter(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR + 1U);
    CanDiagnostics_t before = g_can_diag;

    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_not_ext == before.dropped_not_ext);
    assert(g_can_diag.dropped_wrong_dlc == before.dropped_wrong_dlc);
    assert(g_can_diag.dropped_wrong_type == before.dropped_wrong_type);
    assert(g_can_diag.dropped_wrong_dst == before.dropped_wrong_dst);
    printf("  отбрасывается: src != 0x10, счётчики не растут      OK\n");
}

static void test_rejects_foreign_destination(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID + 3U, CAN_ADDR_CONDUCTOR);
    uint32_t before = g_can_diag.dropped_wrong_dst;

    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_wrong_dst == before + 1U);
    printf("  отбрасывается: чужой dst, счётчик растёт           OK\n");
}

static void test_foreign_destination_checked_last(void)
{
    /* Кадр с плохим DLC и чужим dst: счётчик dst расти не должен,
     * потому что обработка прекращается на DLC. */
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID + 3U, CAN_ADDR_CONDUCTOR);
    uint32_t dst_before = g_can_diag.dropped_wrong_dst;
    uint32_t dlc_before = g_can_diag.dropped_wrong_dlc;

    frame.header.DLC = 4U;
    assert(CAN_IsAcceptedCommand(&frame) == false);
    assert(g_can_diag.dropped_wrong_dst == dst_before);
    assert(g_can_diag.dropped_wrong_dlc == dlc_before + 1U);
    printf("  порядок проверок: dst проверяется последним         OK\n");
}

static void test_parse_mapping(void)
{
    CanRxFrame_t frame = valid_frame(CAN_NODE_ID, CAN_ADDR_CONDUCTOR);
    ParsedCanCommand_t parsed;

    frame.data[0] = 0x07U; /* cmd low  */
    frame.data[1] = 0x04U; /* cmd high */
    frame.data[2] = 0x50U; /* device id */
    frame.data[3] = 0xAAU;
    frame.data[4] = 0xBBU;
    frame.data[5] = 0xCCU;
    frame.data[6] = 0xDDU;
    frame.data[7] = 0xEEU;

    memset(&parsed, 0, sizeof(parsed));
    CAN_ParseCommand(&frame, &parsed);

    assert(parsed.cmd_code == 0x0407U);
    assert(parsed.device_id == 0x50U);
    assert(parsed.src_addr == CAN_ADDR_CONDUCTOR);
    assert(parsed.dst_addr == CAN_NODE_ID);
    assert(parsed.data_len == 5U);
    assert(parsed.data[0] == 0xAAU);
    assert(parsed.data[4] == 0xEEU);
    printf("  разбор: cmd LE, device_id, src/dst, payload[3..7]   OK\n");
}

static void test_parse_maps_another_node(void)
{
    /* Проверяем, что dst берётся из кадра, а не из конфига. */
    CanRxFrame_t frame = valid_frame(CAN_ADDR_BROADCAST, CAN_ADDR_CONDUCTOR);
    ParsedCanCommand_t parsed;

    memset(&parsed, 0, sizeof(parsed));
    CAN_ParseCommand(&frame, &parsed);

    assert(parsed.dst_addr == CAN_ADDR_BROADCAST);
    printf("  разбор: dst = broadcast сохраняется                OK\n");
}

int main(void)
{
    printf("Photometer host test: CAN RX acceptance order\n");

    test_accepts_valid_frame();
    test_accepts_broadcast();
    test_rejects_standard_id();
    test_rejects_remote_without_counter();
    test_rejects_wrong_dlc();
    test_rejects_wrong_msg_type();
    test_rejects_foreign_source_without_counter();
    test_rejects_foreign_destination();
    test_foreign_destination_checked_last();
    test_parse_mapping();
    test_parse_maps_another_node();

    printf("CAN acceptance: PASS (11 проверок)\n");
    return 0;
}
