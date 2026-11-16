/*
 * app_safety.c
 *
 *  Created on: Nov 16, 2026
 *      Author: andrey
 *
 * Единая аппаратная процедура safe-off платы Photometer.
 *
 * Что делает AllOff:
 *   1. деселектирует все SPI-slave (CS_1..CS_9 HIGH);
 *   2. удерживает ADC_RST в неактивном уровне;
 *   3. оставляет CAN-трансивер в normal (STB LOW).
 *
 * Чего AllOff не делает:
 *   - не гасит индикационные LED (стандарт §2.5.1.0);
 *   - не пишет в MCP41100: запись вайпера требует SPI-кадра,
 *     а этот путь обязан работать из fault-хендлеров;
 *   - не формирует CAN-ответов и не принимает доменных решений.
 */

#include "app_safety.h"

#include "main.h"

/* Инициализируется при старте MCU; программного снятия запрета нет. */
static volatile bool app_safety_reset_pending = false;

// --- Выходы платы в безопасное состояние ---

void AppSafety_AllOff(void)
{
    GPIO_InitTypeDef gpio = {0};

    /*
     * Путь независим от FreeRTOS, CAN, SPI-транзакций и Flash:
     * вызывается из startup, fault-хендлеров и Error_Handler.
     */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*
     * Уровни выставляются до перевода пинов в выход,
     * чтобы не сформировать ложный импульс на CS/ADC_RST.
     */
    HAL_GPIO_WritePin(GPIOB,
                      CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
                      CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
                      CS_9_Pin,
                      GPIO_PIN_SET);

    HAL_GPIO_WritePin(ADC_RST_GPIO_Port, ADC_RST_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STB_GPIO_Port, STB_Pin, GPIO_PIN_RESET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = ADC_RST_Pin | STB_Pin;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
               CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
               CS_9_Pin;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Повторная запись фиксирует уровни после смены режима пинов. */
    HAL_GPIO_WritePin(GPIOB,
                      CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
                      CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
                      CS_9_Pin,
                      GPIO_PIN_SET);
}

// --- Запрет активации и подготовка к reset ---

void AppSafety_PrepareReset(void)
{
    /*
     * Состояние IRQ сохраняется: нельзя разрешать прерывания,
     * если вызывающий код их уже запретил.
     */
    const uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();

    /*
     * Запрет и аппаратное отключение выполняются неделимо.
     * Flash, CAN, RTOS-ожиданий и задержек здесь нет.
     */
    app_safety_reset_pending = true;
    AppSafety_AllOff();
    __DSB();

    __set_PRIMASK(saved_primask);
}

bool AppSafety_IsResetPending(void)
{
    return app_safety_reset_pending;
}
