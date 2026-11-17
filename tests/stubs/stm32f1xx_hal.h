/*
 * stm32f1xx_hal.h — хост-заглушка HAL для unit-тестов Photometer.
 *
 * Заменяет реальный HAL только на время сборки тестов (gcc на ПК).
 * Прошивка использует настоящий HAL из Drivers/.
 */
#ifndef STM32F1XX_HAL_STUB_H
#define STM32F1XX_HAL_STUB_H

#include <stdint.h>

#ifndef ENABLE
#define ENABLE  1U
#endif
#ifndef DISABLE
#define DISABLE 0U
#endif

typedef enum {
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

/* --- CAN --- */
typedef struct {
    volatile uint32_t ESR;
    volatile uint32_t MSR;
} CAN_TypeDef;

extern CAN_TypeDef can1_regs;
#define CAN1 (&can1_regs)

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    uint32_t Timestamp;
    uint32_t FilterMatchIndex;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterBank;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterActivation;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

typedef struct {
    CAN_TypeDef *Instance;
    uint32_t ErrorCode;
} CAN_HandleTypeDef;

#define CAN_ID_EXT                 0x00000004U
#define CAN_RTR_DATA               0x00000000U
#define CAN_RTR_REMOTE             0x00000002U
#define CAN_FILTERMODE_IDMASK      0x00000000U
#define CAN_FILTERSCALE_32BIT      0x00000001U
#define CAN_RX_FIFO0               0x00000000U
#define CAN_IT_RX_FIFO0_MSG_PENDING 0x00000002U
#define CAN_IT_RX_FIFO0_FULL        0x00000004U
#define CAN_IT_RX_FIFO0_OVERRUN     0x00000008U
#define CAN_IT_ERROR_WARNING        0x00000400U
#define CAN_IT_ERROR_PASSIVE        0x00000800U
#define CAN_IT_BUSOFF               0x00001000U
#define CAN_IT_LAST_ERROR_CODE      0x00002000U
#define CAN_IT_ERROR                0x00004000U
#define CAN_ESR_EWGF                0x00000001U
#define CAN_ESR_EPVF                0x00000002U
#define CAN_ESR_BOFF                0x00000004U
#define HAL_CAN_ERROR_NONE          0x00000000U

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t mask);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan,
                                       const CAN_TxHeaderTypeDef *header,
                                       const uint8_t payload[],
                                       uint32_t *mailbox);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan);
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef *hcan);

/* --- FLASH --- */
typedef struct {
    uint32_t TypeErase;
    uint32_t Banks;
    uint32_t PageAddress;
    uint32_t NbPages;
} FLASH_EraseInitTypeDef;

#define FLASH_TYPEERASE_PAGES      0x00000001U
#define FLASH_TYPEPROGRAM_WORD     0x00000002U

HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *page_error);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint32_t data);

#endif /* STM32F1XX_HAL_STUB_H */
