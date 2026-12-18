# DDS-240 Photometer Executor

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20CMSIS--V2-0B6E4F)
![CAN](https://img.shields.io/badge/CAN-1%20Mbit%2Fs-2E6FBB)
![Stage](https://img.shields.io/badge/Stage%201%20CAN%20service-PASS-1F8B4C)

Firmware for the **Photometer Executor** board in the DDS-240 analyzer ecosystem.
The board is an STM32F103-based low-level executor responsible for optical
measurement commands received from the DDS-240 Conductor over CAN.

The current firmware milestone validates the common executor layer and adds the
first photometer hardware boundary modules:
CAN transport, dispatcher policy, service commands, persistent NodeID handling,
board safe-state, `spi_bus.*`, `mcp41100_driver.*`, an ADS8688 driver skeleton,
and the first implemented photometer capability command.

## Current Status

| Area | Status |
| --- | --- |
| STM32CubeIDE project | Builds locally |
| FreeRTOS task baseline | Implemented |
| Board safe-state/startup hardening | Implemented |
| CAN transport | Bench validated |
| Service commands `F001..F007` | Bench validated |
| Runtime NodeID provisioning | Bench validated |
| SPI bus infrastructure | Implemented; per-device CLKPhase switching for ADS8688 (SPI mode 1) vs MCP41100 (mode 0) |
| MCP41100 driver | Implemented, bench validated (wiper affects channel gain monotonically) |
| ADS8688 driver | Implemented; SPI mode 1, frame parser fixed, range registers configured at startup, bench PASS |
| Photometer domain commands | `0x0401` SCAN, `0x0403` GET_WAVELENGTH, `0x0404` SCAN_CHANNELS implemented and bench-tested; `0x0402` terminal calibration-failed NACK |
| Photometer service command | `0xF401` SRV_SET_GAIN — engineering wiper override, RAM only |
| SPI validation | MCU-side logic-analyzer smoke PASS; device-level chain verified on bench |

Latest confirmed build:

```text
STM32CubeIDE Debug build after the SCAN_CHANNELS / 0xF401 contract legalization (18.12.2026).
Size: text=42252, data=20, bss=15792. 0 errors, 0 warnings.
```

## Hardware Baseline

Target MCU:

- `STM32F103C8T6`
- `SYSCLK = 64 MHz`
- FreeRTOS CMSIS-V2
- bxCAN at `1 Mbit/s`
- SPI1 at `4 Mbit/s` bring-up speed

Photometer hardware model:

- 8 wavelength channels:
  `340`, `405`, `450`, `510`, `546`, `578`, `630`, `670 nm`
- external 8-channel ADC: `ADS8688` / compatible 8688-family device
- 8 digital potentiometers: `MCP41100` (MCP41xxx family datasheet)
- per-channel analog cascade:
  `photodiode -> MAX4238AUT -> CBM8606 + MCP feedback gain -> ADS8688`

SPI topology:

| Signal | STM32 pin | Function |
| --- | --- | --- |
| `SPI1_SCK` | `PA5` | SPI clock |
| `SPI1_MISO` | `PA6` | SPI MISO |
| `SPI1_MOSI` | `PA7` | SPI MOSI |
| `CS_1..CS_8` | `PB0..PB7` | MCP gain channels |
| `CS_9` | `PB8` | external ADC |
| `ADC_RST` | `PA0` | external ADC reset |
| `STB` | `PA1` | CAN transceiver standby |
| `LED_CAN` | `PA2` | CAN activity/status |
| `LED_WORK` | `PA3` | system activity/status |

All SPI chip-select lines are active-low and must idle high.

## Firmware Architecture

Main application layers:

```text
Core/
  STM32Cube HAL startup, interrupts, generated RTOS object creation

App/inc, App/src
  common executor config, queues, flash config, board safety, SPI bus, CAN protocol helpers,
  MCP41100 and ADS8688 boundary drivers

App/src/tasks
  task_can_handler    bxCAN RX/TX transport owner
  task_dispatcher     service/domain routing and ACK/NACK policy
  task_photometer     photometer domain task: GET_WAVELENGTH, SCAN source path, CALIBRATE NACK
  task_watchdog       supervisor: 1000 ms period, strict progress mask, IWDG owner

App_users
  SocketCAN bench scripts
```

RTOS objects:

- tasks:
  `task_can_handle`, `task_dispatcher`, `task_photometer`, `task_watchdog`
- queues:
  `can_rx_queue`, `can_tx_queue`, `dispatcher_queue`, `photometer_queue`
- mutexes:
  `config_mutex`, `spi_mutex`

Startup hardening:

- `AppSafety_AllOff()` sets `CS_1..CS_9 = HIGH`, `ADC_RST = HIGH`, `STB = LOW`, re-configures the
  pins as outputs and drives the same levels again; it is safe to call from fault handlers
- status LEDs are not extinguished by safe-state (DDS-240_ECOSYSTEM_STANDARD §2.5.1.0)
- five fault handlers call `__disable_irq()` and then `AppSafety_AllOff()`
  (`Core/Src/stm32f1xx_it.c:78-151`); `Error_Handler()` does the same before `DSB`/`ISB` and the
  terminal loop (`Core/Src/main.c:546-557`)
- `AppSafety_PrepareReset()` sets the reset latch, saves `PRIMASK`, disables interrupts, calls
  `AllOff` and restores `PRIMASK`; after the latch new commands get `NACK(CAN_ERR_DEVICE_BUSY)`
- `config_mutex`, `spi_mutex`, all queues and all tasks are checked before scheduler start;
  startup/resource failures enter board safe-state
- MCP41100 wipers are not forced to maximum resistance: an SPI frame needs the SPI mutex, which
  cannot be taken from a fault handler. The wiper keeps its last code; current limiting is done in
  task context before `AllOff`
- watchdog supervisor runs at 1000 ms with a strict progress mask and is the only IWDG owner;
  loss of progress from any client ends in `Error_Handler()`, not a silent reset

## CAN Executor Contract

DDS-240 executor CAN profile:

- 29-bit Extended ID only
- strict `DLC = 8`
- Conductor address: `0x10`
- Photometer default NodeID: `0x50`
- Photometer device type: `0x04`

Common service commands currently implemented:

| Command | Code | Status |
| --- | --- | --- |
| `GET_DEVICE_INFO` | `0xF001` | implemented, bench validated |
| `REBOOT` | `0xF002` | implemented, bench validated |
| `FLASH_COMMIT` | `0xF003` | implemented, bench validated |
| `GET_UID` | `0xF004` | implemented, bench validated |
| `SET_NODE_ID` | `0xF005` | implemented, bench validated |
| `FACTORY_RESET` | `0xF006` | implemented, bench validated |
| `GET_STATUS` | `0xF007` | implemented, bench validated |

Photometer low-level commands reserved for the domain layer:

| Command | Code | Current behavior |
| --- | --- | --- |
| `PHOTOMETER_SCAN` | `0x0401` | MCP gain apply, ADS8688 readout, one DATA + DONE. Uncalibrated or out-of-window raw is reported in `scan_status`, not as a NACK; only an ADC transport/protocol failure NACKs. Bench PASS 18.12.2026 |
| `PHOTOMETER_CALIBRATE` | `0x0402` | routed to domain backend, terminal `NACK(CAN_ERR_PHOT_CALIBRATION_FAILED)` until real calibration algorithm exists |
| `PHOTOMETER_GET_WAVELENGTH` | `0x0403` | implemented per channel, `ACK -> DATA -> DONE` |
| `PHOTOMETER_SCAN_CHANNELS` | `0x0404` | batch read of channels `1..7` at one optical position: ACK, one DATA per channel (`seq=0x80`, `byte 6` = applied wiper), DONE selector `0xFF`. Channel `0` is excluded only here. Bench PASS 18.12.2026 |

Photometer service-plane command (not a domain command, never used by a
Conductor recipe — see `dds240_global_config.h`):

| Command | Code | Current behavior |
| --- | --- | --- |
| `SRV_PHOTOMETER_SET_GAIN` | `0xF401` | engineering override of the MCP41100 wiper for channel `1..7`: ACK, DONE selector = channel. RAM only, resets to `0x80`, invalidates that channel's calibration |

Photometer DATA packing (six command-defined bytes):

```text
byte 0    wavelength_ch 0..7
byte 1    scan_status
byte 2..3 raw_adc UINT16 LE
byte 4    applied MCP41100 wiper code 0..255
byte 5    reserved = 0
```

Normal response pattern:

```text
COMMAND -> ACK -> DATA... -> DONE
COMMAND -> ACK -> NACK
```

Transport drops such as wrong destination, wrong message type, Standard ID and
wrong DLC are intentionally silent.

## Bench Validation

Stage 1 service-level validation has been completed on a SocketCAN bench with
a CAN adapter acting as the Conductor emulator.

Validated groups:

- CAN adapter baseline: `can0`, `1 Mbit/s`, `ERROR-ACTIVE`
- direct `F001 GET_DEVICE_INFO`
- broadcast `F001 GET_DEVICE_INFO`
- `F004 GET_UID`
- `F007 GET_STATUS` with 18 common metrics
- non-discovery broadcast drop policy
- foreign destination drop
- wrong message type drop
- wrong DLC drop
- Standard ID filter
- unknown command terminal `NACK`
- `FLASH_COMMIT`
- invalid and valid `SET_NODE_ID`
- wrong and valid `REBOOT`
- wrong and valid `FACTORY_RESET`
- current photometer domain routing stub for scan/calibrate

SPI device-level validation is intentionally not marked as passed yet. The
shared `spi_bus.*` layer, MCP41100 driver and ADS8688 skeleton are implemented,
but ADS8688 command/response sequencing, MISO behavior, MCP device semantics
and fault recovery still require hardware validation. MCU-side CS/SCK/MOSI
timing has been checked with a logic analyzer for connected lines.

## Host Tests

`tests/` contains host-side unit tests that build and run on a PC (no board, no toolchain):
plain `gcc`, HAL and RTOS replaced by stubs.

```bash
./tests/run_tests.sh
```

| Test | Coverage |
|---|---|
| `test_can_acceptance.c` | acceptance order `IDE -> RTR -> DLC -> msg_type -> src == 0x10 -> dst`; DROP counters (none for RTR/src); `dst` checked last; `CAN_ParseCommand()` mapping |
| `test_config_checksum.c` | CRC16 (`0xFFFF`, poly `0xA001`, over `offsetof(checksum)`); NodeID range `0x50..0x5F`; `AppConfig_LoadDefaults()`; `AppConfig_t` layout (16 bytes, checksum at 14) |

Modules are included as `#include "../App/src/...c"` so static helpers are tested without
changing their visibility. Current result: 16 checks, all PASS, zero warnings with `-Werror`.

Not covered on host: SCAN (ADS8688 over SPI), MCP41100 wipers, calibration — bench only.
`AppConfig_Init/Commit/FactoryReset` are not called on host because they address the real
Flash page `0x0800FC00`.

## SocketCAN Test Script

The project includes an executor-style bench helper:

```bash
./App_users/can_photometer_service_test.sh
```

Prepare `can0`:

```bash
./App_users/can_photometer_service_test.sh setup
```

Run safe service tests without valid reset/factory reset:

```bash
./App_users/can_photometer_service_test.sh all-safe
```

Run valid reset/factory-reset tests explicitly:

```bash
ALLOW_RESET_TESTS=1 ./App_users/can_photometer_service_test.sh reset-tests
```

Manual smoke examples:

```bash
candump can0 -x
cansend can0 00501000#01F0000000000000
cansend can0 00501000#07F0000000000000
```

## Build

The project is generated for STM32CubeIDE 1.19.x.

From STM32CubeIDE:

1. Import the project.
2. Select the Debug configuration.
3. Build `STM32F103_photometer`.

Headless local build, if the STM32CubeIDE GCC toolchain is in `PATH`:

```bash
make -C Debug all -j4
```

`Debug/` is generated by STM32CubeIDE and is not versioned (`.gitignore` ignores it, as in
every board of the ecosystem). On a fresh clone the build files are recreated by importing the
project and building once; `App/src/drivers` is picked up automatically because the source entry
covers the whole `App` tree. Hand-edits of `Debug/*` (subdir makefiles, `objects.list`) exist only
in the local working copy.

## Repository Layout

```text
App/
  inc/                 application headers (config, safety, flash, CAN protocol)
  inc/drivers/         boundary driver headers (spi_bus, MCP41100, ADS8688)
  inc/tasks/           task headers
  src/                 application modules
  src/drivers/         boundary driver implementations
  src/tasks/           FreeRTOS task entry implementations

App_users/
  can_photometer_service_test.sh

Core/
  STM32Cube generated startup, main, interrupts

Drivers/
  STM32 HAL and CMSIS

Middlewares/
  FreeRTOS

readme/
  local workspace documentation pointers
```

## Next Work

Immediate next engineering tasks:

- confirm `ADC_RST` and `STB` active levels on hardware
- implement GPIO helpers for ADC reset, CAN standby and status LEDs
- bench-validate ADS8688 readout code with hardware validation still open
- define shared service/debug diagnostics strategy for MCP/ADS internals
- CAN bench-test channel-level `PHOTOMETER_GET_WAVELENGTH`
- implement real `PHOTOMETER_CALIBRATE` algorithm without fake success
- hardware-validate `PHOTOMETER_SCAN` with real ADS/MCP/raw data

Hardware-dependent validation still required:

- ADS8688 command/response sequence
- MCP frame timing and gain-code application
- CPOL/CPHA validation per SPI device
- SCLK, CS setup/hold and all-CS-deassert recovery with a logic analyzer

## Documentation

This firmware repository contains the publishable firmware project. During local
development, detailed DDS-240 ecosystem documentation is maintained in the
workspace-level `DDS-240_readme` folder. The local pointer file is:

```text
readme/README.md
```

## 2026-11-13 — RTOS resources: TX queue and heap

Aligned with `DDS-240_ECOSYSTEM_STANDARD.md` §1.3 (RTOS resource provisioning):

- `CAN_TX_QUEUE_LEN` `16` → `32`. `GET_STATUS (F007)` returns 18 metrics, so its
  response is `ACK + 18 DATA + DONE`; 16 queue slots + 3 bxCAN mailboxes left zero
  margin for any concurrent frame.
- `configTOTAL_HEAP_SIZE` `8192` → `10240` (CubeMX parameter; `.ioc` and
  `FreeRTOSConfig.h` updated together).
- `configUSE_NEWLIB_REENTRANT` is already disabled and no newlib calls exist in
  `App/` or `Core/Src`.
- `CAN_RX_QUEUE_LEN = 16`, `DISPATCHER_QUEUE_LEN = 8`, `PHOTOMETER_QUEUE_LEN = 4`
  are unchanged.

Debug build after the change: text `39592`, data `16`, bss `15776`, 0 warnings;
RAM headroom to `_estack` is `6224` bytes.

BENCH NOT RUN after this change: the 18-metric F007 response was validated on the
previous 16-slot queue, so the 266/308 requests/s load step must be repeated.

## 2026-11-13 — Reset cause capture (LU-04.4, scope A)

`RCC->CSR` is captured at boot into `volatile uint32_t g_app_reset_csr` (USER CODE PV) and the sticky reset flags are cleared before `HAL_Init()`, matching the Heater/Cooler pattern. The value is available to the debugger only; exporting it over CAN is backlog. Build PASS: text 39624 / data 16 / bss 15784, 0 warnings.

## 2026-11-16 — Семейный диапазон NodeID в F005

Адресация приведена к канону `dds240_global_config.h`: границы семейства заданы в
`App/inc/app_config.h` как `CAN_NODE_ID / CAN_NODE_ID_MIN / CAN_NODE_ID_MAX`, макросы
`CAN_DYNAMIC_NODE_ID_MIN/MAX` удалены из `can_protocol.h`. Валидация F005 (SET_NODE_ID) и
`AppConfig_IsValidNodeId` сравнивают только с границами семейства — прежняя форма
«0x02..0x7F, кроме 0x10» устарела и не отражала фактическое разбиение адресов по платам.

Debug-сборка PASS: text 40536 / data 16 / bss 15792, 0 ошибок, 0 предупреждений.
Прошивка не выполнялась, BENCH NOT RUN (приёмка F005 не перепроверялась на железе).

## 2026-11-17 — Единый Magic Key и единая структура конфига (PU-07, часть 2)

`APP_CONFIG_MAGIC` `0x50484F54` ("PHOT") → `0x55AAEEFF` — канон экосистемы
(`DDS-240_ECOSYSTEM_STANDARD` §3.2.4). Поле `version` удалено, `AppConfig_t` приведена
к общему виду всех исполнителей: `magic (u32) + performer_id (u8) + reserved[9] + checksum (u16)`,
16 байт, CRC16 Poly `0xA001`, `checksum` последним полем.

Последствие: конфигурация, сохранённая прежней прошивкой, не опознаётся. Плата стартует
с `CAN_NODE_ID` = `0x50`; адрес выставляется заново через `F005 SET_NODE_ID` + `F003 FLASH_COMMIT`.

Debug-сборка PASS: text 40520 / data 16 / bss 15792, 0 ошибок, 0 предупреждений.
Прошивка не выполнялась, BENCH NOT RUN.

## 2026-11-17 — Транспорт: канонический порядок приёма (шаг A)

`App/src/tasks/task_can_handler.c`: проверки приёма выделены в `CAN_IsAcceptedCommand()` и
`CAN_ParseCommand()` по образцу `STM32F103_heater_cooler`. Порядок приведён к канону
`DDS-240_ECOSYSTEM_STANDARD` §2.2: `IDE -> RTR -> DLC -> msg_type -> src == 0x10 -> dst`.
Remote-кадры и кадры с чужим source отбрасываются молча, без счётчиков; набор F007 остаётся
18 метрик `0x0001..0x0012`. Ранее Photometer был единственной из восьми F103-плат без проверок
RTR и source. Debug-сборка PASS: text 40632 / data 16 / bss 15792, 0/0. BENCH NOT RUN.

## 2026-11-17 — Flash: проверка разблокировки в `AppConfig_Commit` (шаг B)

`App/src/app_flash.c`: `AppConfig_Commit()` проверяет результат `HAL_FLASH_Unlock()` и при отказе
освобождает мьютекс и возвращает `false` до `HAL_FLASHEx_Erase`, как это уже делал
`AppConfig_FactoryReset()`. Debug-сборка PASS: text 40648 / data 16 / bss 15792, 0/0.
BENCH NOT RUN — отказ разблокировки на железе не воспроизводился.

## 2026-11-17 — PU-08: структура драйверов

Драйверы вынесены в `App/inc/drivers/` и `App/src/drivers/` (`spi_bus`, `mcp41100_driver`,
`ads8688_driver`), подключение — `#include "drivers/..."`, как в `heater_cooler`, `lld`,
`sensors` и `step_motors_refactored`. Сборочные файлы Debug обновлены
(`Debug/App/src/drivers/subdir.mk`, `-include` в `Debug/makefile`, `Debug/objects.list`).
Clean Debug build PASS: text 40648 / data 16 / bss 15792, 0/0 — идентично состоянию до переноса.

## 2026-11-17 — HOST-тесты (`tests/`)

Создан каталог `tests/` по образцу `scanner/tests` и `step_motors_refactored/tests`: две standalone
C-программы, заглушки HAL/RTOS, `run_tests.sh`. Покрыты правила приёма кадров (шаг A), CRC16 конфига,
диапазон NodeID, дефолты и раскладка `AppConfig_t`. Прогон: **16 проверок, все PASS**, 0 предупреждений
при `-Wall -Wextra -Werror`.
