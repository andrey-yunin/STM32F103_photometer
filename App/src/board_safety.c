/*
 * board_safety.c
 *
 *  Created on: Jun 11, 2026
 *      Author: andrey
 */

#include "board_safety.h"
#include "main.h"

void Board_EnterSafeState(void)
{
    GPIO_InitTypeDef gpio = {0};

    /*
     * Keep this path independent from FreeRTOS, CAN, SPI transactions and
     * Flash. It must be callable from startup and fault paths.
     */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*
     * Safe-state GPIO levels:
     * - CS_1..CS_9 HIGH: all active-low SPI slaves deselected.
     * - ADC_RST HIGH: ADS8688 RST/PD inactive; no reset/power-down pulse here.
     * - STB LOW: MCP2562 normal/active CAN.
     * - LED_CAN/LED_WORK LOW: current Cube startup off state.
     *
     * Preload output data before switching pins to output mode. CS and LED
     * levels are repeated after GPIO init for deterministic startup/fault paths.
     */
    HAL_GPIO_WritePin(GPIOB,
                      CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
                      CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
                      CS_9_Pin,
                      GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA,
                      LED_CAN_Pin | LED_WORK_Pin,
                      GPIO_PIN_RESET);

    HAL_GPIO_WritePin(ADC_RST_GPIO_Port, ADC_RST_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STB_GPIO_Port, STB_Pin, GPIO_PIN_RESET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = ADC_RST_Pin | STB_Pin | LED_CAN_Pin | LED_WORK_Pin;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
               CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
               CS_9_Pin;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB,
                      CS_1_Pin | CS_2_Pin | CS_3_Pin | CS_4_Pin |
                      CS_5_Pin | CS_6_Pin | CS_7_Pin | CS_8_Pin |
                      CS_9_Pin,
                      GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOA,
                      LED_CAN_Pin | LED_WORK_Pin,
                      GPIO_PIN_RESET);
}
