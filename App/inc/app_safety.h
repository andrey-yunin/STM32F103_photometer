/*
 * app_safety.h
 *
 *  Created on: Nov 16, 2026
 *      Author: andrey
 *
 * Общий аппаратный safe-off API Photometer Executor.
 *
 * Канонический набор экосистемы:
 *   AppSafety_AllOff / AppSafety_PrepareReset / AppSafety_IsResetPending.
 */

#ifndef INC_APP_SAFETY_H_
#define INC_APP_SAFETY_H_

#include <stdbool.h>

/*
 * Переводит выходы платы в безопасное состояние:
 *   - CS_1..CS_9 HIGH: все SPI-slave деселектированы;
 *   - ADC_RST HIGH: импульс сброса/выключения ADC не формируется;
 *   - STB LOW: CAN-трансивер в normal, связь сохраняется.
 *
 * Индикационные LED не изменяются: на зависшей плате индикация
 * должна отличать отказ ПО от потери питания (стандарт §2.5.1.0).
 *
 * Не использует SPI, RTOS, Flash и CAN: вызывается из startup
 * и из fault-хендлеров.
 */
void AppSafety_AllOff(void);

/*
 * Фиксирует запрет активации выходов и переводит плату в safe-state.
 * Запрет снимается только перезапуском MCU.
 * Вызывается из задачи после проверки сервисного ключа.
 */
void AppSafety_PrepareReset(void);

/*
 * Показывает, началась ли подготовка к reset.
 * Проверку и последующую активацию выходов необходимо защищать
 * от переключения задач как единую операцию.
 */
bool AppSafety_IsResetPending(void);

#endif /* INC_APP_SAFETY_H_ */
