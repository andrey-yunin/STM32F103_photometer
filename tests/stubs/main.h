/*
 * main.h — хост-заглушка platform-шапки Photometer.
 * Заменяет Core/Inc/main.h при сборке unit-тестов.
 */
#ifndef MAIN_H
#define MAIN_H

#include "stm32f1xx_hal.h"

void Error_Handler(void);

typedef uint32_t TickType_t;
#ifndef pdMS_TO_TICKS
#define pdMS_TO_TICKS(ms)   ((TickType_t)(ms))
#endif

/* CMSIS/Core intrinsics, в прошивке приходят из cmsis_gcc.h */
#ifndef __get_PRIMASK
#define __get_PRIMASK()         (0U)
#endif
#ifndef __set_PRIMASK
#define __set_PRIMASK(x)        ((void)(x))
#endif
#ifndef __disable_irq
#define __disable_irq()         ((void)0)
#endif

#endif /* MAIN_H */
