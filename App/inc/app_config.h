/*
 * app_config.h
 *
 *  Created on: Jun 8, 2026
 *      Author: andrey
 */

#ifndef INC_APP_CONFIG_H_
#define INC_APP_CONFIG_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Firmware version */
#define FW_REV_MAJOR                 0x01
#define FW_REV_MINOR                 0x00
#define FW_REV_PATCH                 0x00

// --- Идентификация на шине CAN ---
// NodeID по умолчанию — младший адрес семейства (dds240_global_config.h).
#define CAN_NODE_ID                 0x50
// Семейство Photometer на шине: 0x50..0x5F (CAN_ADDR_*_BOARD_BASE/LAST в dds240_global_config.h).
#define CAN_NODE_ID_MIN             0x50
#define CAN_NODE_ID_MAX             0x5F

/* CAN payload */
#define CAN_DATA_MAX_LEN             8U

/* FreeRTOS queue lengths */
#define CAN_RX_QUEUE_LEN             16U
#define CAN_TX_QUEUE_LEN             32U   /* F007: 18 DATA + DONE + запас (DDS-240_ECOSYSTEM_STANDARD §1.3) */
#define DISPATCHER_QUEUE_LEN         8U
#define PHOTOMETER_QUEUE_LEN         4U

/* CAN handler task flags */
#define FLAG_CAN_RX                  0x01U
#define FLAG_CAN_TX                  0x02U
/* Аппаратный bus-off: CAN-задача выполняет восстановление по флагу */
#define FLAG_CAN_BUSOFF              0x04U

/* Photometer constants */
#define PHOTOMETER_CHANNEL_COUNT     8U
#define PHOTOMETER_ID_DEFAULT        0U
#define PHOTOMETER_WAVELENGTH_MASK_ALL  0xFFU

/* CAN Handler -> Dispatcher */
typedef struct {
    uint16_t cmd_code;              /* Payload bytes 0..1, little-endian */
    uint8_t  device_id;             /* Payload byte 2: executor-local target id */
    uint8_t  src_addr;              /* CAN Extended ID source address */
    uint8_t  dst_addr;              /* CAN Extended ID destination address */
    uint8_t  data[5];               /* Payload bytes 3..7 */
    uint8_t  data_len;              /* Number of valid bytes in data[] */
} ParsedCanCommand_t;

/* Dispatcher -> Photometer task */
typedef struct {
    uint16_t cmd_code;              /* Original low-level command for ACK/NACK/DONE */
    uint8_t  wavelength_channel;    /* Executor-local wavelength channel 0..7 */
    uint8_t  calibration_type;      /* 0=air, 1=water for CALIBRATE */
    uint8_t  flags;                 /* Reserved for future command options */
    uint8_t  data[4];               /* Reserved command parameters */
    uint8_t  data_len;
} PhotometerCommand_t;

/* Raw CAN RX frame wrapper */
typedef struct {
    CAN_RxHeaderTypeDef header;
    uint8_t data[CAN_DATA_MAX_LEN];
} CanRxFrame_t;

/* Raw CAN TX frame wrapper */
typedef struct {
    CAN_TxHeaderTypeDef header;
    uint8_t data[CAN_DATA_MAX_LEN];
} CanTxFrame_t;


#endif /* INC_APP_CONFIG_H_ */
