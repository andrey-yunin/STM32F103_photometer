# Photometer HOST-тесты

Тесты собираются обычным `gcc` на ПК и не требуют платы. HAL и CMSIS-RTOS2
подменяются заглушками из `stubs/` — по образцу `STM32F103_scanner/tests` и
`STM32F103_step_motors_refactored/tests`.

## Запуск

```bash
./tests/run_tests.sh
```

или из этого каталога:

```bash
./run_tests.sh
```

Скрипт собирает каждый тест с `-Wall -Wextra -Werror` и запускает его.
Ненулевой код возврата любого теста останавливает прогон.

## Состав

| Тест | Что проверяет |
|---|---|
| `test_can_acceptance.c` | канонический порядок приёма `IDE → RTR → DLC → msg_type → src == 0x10 → dst`, отбрасывание remote-кадров и чужого source без инкремента DROP-счётчиков, проверку `dst` последней, разбор `CAN_ParseCommand()` |
| `test_config_checksum.c` | CRC16 (poly `0xA001`, init `0xFFFF`) по `offsetof(checksum)`, диапазон NodeID `0x50..0x5F`, дефолты `AppConfig_LoadDefaults()`, раскладку `AppConfig_t` (16 байт) |

`tests/stubs/`:

- `stm32f1xx_hal.h`, `hal_stub.c` — типы и константы HAL, вызовы возвращают успех;
- `cmsis_os.h`, `os_stub.c` — очереди и мьютексы «всегда успешны», тики монотонны;
- `main.h` — `Error_Handler()` и intrinsics CMSIS (`__get_PRIMASK`, `__disable_irq`).

## Ограничения

- `AppConfig_Init()`, `AppConfig_Commit()`, `AppConfig_FactoryReset()` на хосте
  не вызываются: они адресуют реальную Flash `0x0800FC00`. Тестами покрыта только
  чистая логика (CRC, диапазон адреса, дефолты).
- SCAN (ADS8688/SPI), вайперы MCP41100 и калибровка на хосте не проверяются —
  это стенд.
- Сквозные сервисные команды F001–F007 проверяются на железе скриптом
  `App_users/can_photometer_service_test.sh`.
