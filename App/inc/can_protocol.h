/*
 * can_protocol.h
 *
 *  Created on: Jun 8, 2026
 *      Author: andrey
 */

#ifndef INC_CAN_PROTOCOL_H_
#define INC_CAN_PROTOCOL_H_

#include <stdint.h>

/* DDS-240 executor CAN bus uses 29-bit Extended ID and strict DLC=8. */
#define CAN_FRAME_DLC                 8U
#define CAN_DATA_PAYLOAD_MAX          6U

/* Priority: CAN ID bits 28..26 */
#define CAN_PRIORITY_HIGH             0U
#define CAN_PRIORITY_NORMAL           1U

/* Message type: CAN ID bits 25..24 */
#define CAN_MSG_TYPE_COMMAND          0U
#define CAN_MSG_TYPE_ACK              1U
#define CAN_MSG_TYPE_NACK             2U
#define CAN_MSG_TYPE_DATA_DONE_LOG    3U

/* DATA/DONE/LOG subtype: payload byte 0 when msg_type == DATA_DONE_LOG */
#define CAN_SUB_TYPE_DONE             0x01U
#define CAN_SUB_TYPE_DATA             0x02U
#define CAN_SUB_TYPE_LOG              0x03U

/* DATA sequence byte: payload byte 1 */
#define CAN_DATA_SEQ_EOT_MASK         0x80U
#define CAN_DATA_SEQ_INDEX_MASK       0x7FU

/* DDS-240 node addresses */
#define CAN_ADDR_BROADCAST            0x00U
#define CAN_ADDR_HOST                 0x01U
#define CAN_ADDR_CONDUCTOR            0x10U
#define CAN_ADDR_MOTOR_BOARD          0x20U
#define CAN_ADDR_PUMP_BOARD           0x30U
#define CAN_ADDR_THERMO_BOARD         0x40U
#define CAN_ADDR_PHOTOMETER_BOARD     0x50U

/* Dynamic NodeID range for service provisioning */

/* Device type IDs returned by GET_DEVICE_INFO */
#define CAN_DEVICE_TYPE_MOTION        0x01U
#define CAN_DEVICE_TYPE_THERMO        0x02U
#define CAN_DEVICE_TYPE_FLUIDIC       0x03U
#define CAN_DEVICE_TYPE_PHOTOMETER    0x04U

/* Common service commands */
#define CAN_CMD_SRV_GET_DEVICE_INFO   0xF001U
#define CAN_CMD_SRV_REBOOT            0xF002U
#define CAN_CMD_SRV_FLASH_COMMIT      0xF003U
#define CAN_CMD_SRV_GET_UID           0xF004U
#define CAN_CMD_SRV_SET_NODE_ID       0xF005U
#define CAN_CMD_SRV_FACTORY_RESET     0xF006U
#define CAN_CMD_SRV_GET_STATUS        0xF007U

/* Photometer low-level commands */
#define CAN_CMD_PHOTOMETER_SCAN             0x0401U
#define CAN_CMD_PHOTOMETER_CALIBRATE        0x0402U
#define CAN_CMD_PHOTOMETER_GET_WAVELENGTH   0x0403U
#define CAN_CMD_PHOTOMETER_SCAN_CHANNELS    0x0404U

/*
 * Photometer service-plane wiper override.
 *
 * Not a domain command and never used by a Conductor recipe: the Conductor does
 * not select MCP wiper codes, gain belongs to PHOTOMETER_CALIBRATE (0x0402).
 * This lives in the 0xF4xx Photometer service namespace and exists only for the
 * engineering/service tool while bringing a board up.
 */
#define CAN_CMD_SRV_PHOTOMETER_SET_GAIN     0xF401U

/* Photometer executor-local channels */
#define CAN_PHOTOMETER_CHANNEL_COUNT        8U
#define CAN_PHOTOMETER_CHANNEL_340          0U
#define CAN_PHOTOMETER_CHANNEL_405          1U
#define CAN_PHOTOMETER_CHANNEL_450          2U
#define CAN_PHOTOMETER_CHANNEL_510          3U
#define CAN_PHOTOMETER_CHANNEL_546          4U
#define CAN_PHOTOMETER_CHANNEL_578          5U
#define CAN_PHOTOMETER_CHANNEL_630          6U
#define CAN_PHOTOMETER_CHANNEL_670          7U

/* Host/Conductor wavelength mask bits. Low-level commands use channel id. */
#define CAN_PHOTOMETER_WL_340_MASK          0x01U
#define CAN_PHOTOMETER_WL_405_MASK          0x02U
#define CAN_PHOTOMETER_WL_450_MASK          0x04U
#define CAN_PHOTOMETER_WL_510_MASK          0x08U
#define CAN_PHOTOMETER_WL_546_MASK          0x10U
#define CAN_PHOTOMETER_WL_578_MASK          0x20U
#define CAN_PHOTOMETER_WL_630_MASK          0x40U
#define CAN_PHOTOMETER_WL_670_MASK          0x80U
#define CAN_PHOTOMETER_WL_ALL_MASK          0xFFU

/* Photometer operation timeout hints */
#define CAN_PHOTOMETER_SCAN_TIMEOUT_MS               250UL
#define CAN_PHOTOMETER_CALIBRATE_CHANNEL_TIMEOUT_MS  1000UL
#define CAN_PHOTOMETER_CALIBRATE_TOTAL_TIMEOUT_MS    10000UL

/* Photometer runtime state values */
#define CAN_PHOTOMETER_STATE_INIT                    0U
#define CAN_PHOTOMETER_STATE_READY                   1U
#define CAN_PHOTOMETER_STATE_BUSY_SCAN               2U
#define CAN_PHOTOMETER_STATE_BUSY_CALIBRATE          3U
#define CAN_PHOTOMETER_STATE_NEED_CALIBRATION        4U
#define CAN_PHOTOMETER_STATE_FAULT                   5U
#define CAN_PHOTOMETER_STATE_SAFE_STATE              6U

/* Photometer scan status values */
#define CAN_PHOTOMETER_SCAN_STATUS_OK                0U
#define CAN_PHOTOMETER_SCAN_STATUS_CAL_RECOMMENDED   1U
#define CAN_PHOTOMETER_SCAN_STATUS_CAL_REQUIRED      2U
#define CAN_PHOTOMETER_SCAN_STATUS_ADC_OVER_RANGE    3U
#define CAN_PHOTOMETER_SCAN_STATUS_ADC_UNDER_RANGE   4U
#define CAN_PHOTOMETER_SCAN_STATUS_LAMP_FAULT        5U
#define CAN_PHOTOMETER_SCAN_STATUS_ADC_ERROR         6U
#define CAN_PHOTOMETER_SCAN_STATUS_MCP_ERROR         7U
#define CAN_PHOTOMETER_SCAN_STATUS_INVALID_WL_MASK   8U
#define CAN_PHOTOMETER_SCAN_STATUS_BUSY              9U
#define CAN_PHOTOMETER_SCAN_STATUS_NOT_READY         10U

/* Photometer calibration status values */
#define CAN_PHOTOMETER_CAL_STATUS_OK                 0U
#define CAN_PHOTOMETER_CAL_STATUS_REQUIRED           1U
#define CAN_PHOTOMETER_CAL_STATUS_IN_PROGRESS        2U
#define CAN_PHOTOMETER_CAL_STATUS_FAILED             3U
#define CAN_PHOTOMETER_CAL_STATUS_BAD_REFERENCE      4U
#define CAN_PHOTOMETER_CAL_STATUS_ADC_UNDER_RANGE    5U
#define CAN_PHOTOMETER_CAL_STATUS_ADC_OVER_RANGE     6U
#define CAN_PHOTOMETER_CAL_STATUS_GAIN_LIMIT_REACHED 7U
#define CAN_PHOTOMETER_CAL_STATUS_MCP_ERROR          8U
#define CAN_PHOTOMETER_CAL_STATUS_ADC_ERROR          9U
#define CAN_PHOTOMETER_CAL_STATUS_LAMP_NOT_STABLE    10U
#define CAN_PHOTOMETER_CAL_STATUS_TIMEOUT            11U

/* Common executor NACK namespace: одинаковые значения для всех плат. */
#define CAN_ERR_NONE                  0x0000U
#define CAN_ERR_UNKNOWN_CMD           0x0001U
#define CAN_ERR_INVALID_DEVICE_ID     0x0002U
#define CAN_ERR_DEVICE_BUSY           0x0003U
#define CAN_ERR_INVALID_KEY           0x0004U
#define CAN_ERR_FLASH_WRITE           0x0005U
#define CAN_ERR_INVALID_PARAM         0x0006U

/* Photometer domain NACK namespace: 0xE500..0xE5FF, Host maps to ERR_PHOT_*. */
#define CAN_ERR_PHOT_CALIBRATION_REQUIRED            0xE500U
#define CAN_ERR_PHOT_ADC_OVER_RANGE                  0xE501U
#define CAN_ERR_PHOT_ADC_UNDER_RANGE                 0xE502U
#define CAN_ERR_PHOT_GAIN_LIMIT                      0xE503U
#define CAN_ERR_PHOT_BAD_REFERENCE                   0xE504U
#define CAN_ERR_PHOT_LAMP_NOT_STABLE                 0xE505U
#define CAN_ERR_PHOT_ADC_ERROR                       0xE506U
#define CAN_ERR_PHOT_MCP_ERROR                       0xE507U
#define CAN_ERR_PHOT_SPI_ERROR                       0xE508U
#define CAN_ERR_PHOT_CALIBRATION_FAILED              0xE509U
#define CAN_ERR_PHOT_UNSUPPORTED_WAVELENGTH          0xE50AU
#define CAN_ERR_PHOT_NOT_READY                       0xE50BU

/* GET_STATUS metric IDs */
#define CAN_STATUS_RX_TOTAL             0x0001U
#define CAN_STATUS_TX_TOTAL             0x0002U
#define CAN_STATUS_RX_QUEUE_OVERFLOW    0x0003U
#define CAN_STATUS_TX_QUEUE_OVERFLOW    0x0004U
#define CAN_STATUS_DISPATCHER_OVERFLOW  0x0005U
#define CAN_STATUS_DROP_NOT_EXT         0x0006U
#define CAN_STATUS_DROP_WRONG_DST       0x0007U
#define CAN_STATUS_DROP_WRONG_TYPE      0x0008U
#define CAN_STATUS_DROP_WRONG_DLC       0x0009U
#define CAN_STATUS_TX_MAILBOX_TIMEOUT   0x000AU
#define CAN_STATUS_TX_HAL_ERROR         0x000BU
#define CAN_STATUS_ERROR_CALLBACK       0x000CU
#define CAN_STATUS_ERROR_WARNING        0x000DU
#define CAN_STATUS_ERROR_PASSIVE        0x000EU
#define CAN_STATUS_BUS_OFF              0x000FU
#define CAN_STATUS_LAST_HAL_ERROR       0x0010U
#define CAN_STATUS_LAST_ESR             0x0011U
#define CAN_STATUS_APP_QUEUE_OVERFLOW   0x0012U

/* Magic keys for protected service commands */
#define SRV_MAGIC_REBOOT              0x55AAU
#define SRV_MAGIC_FACTORY_RESET       0xDEADU

/* Build 29-bit Extended CAN ID. Reserved low byte remains zero. */
#define CAN_BUILD_ID(priority, msg_type, dst_addr, src_addr) \
      ((uint32_t)((((uint32_t)(priority) & 0x07U) << 26) | \
                  (((uint32_t)(msg_type) & 0x03U) << 24) | \
                  (((uint32_t)(dst_addr)  & 0xFFU) << 16) | \
                  (((uint32_t)(src_addr)  & 0xFFU) << 8)))

#define CAN_GET_PRIORITY(id)          ((uint8_t)(((id) >> 26) & 0x07U))
#define CAN_GET_MSG_TYPE(id)          ((uint8_t)(((id) >> 24) & 0x03U))
#define CAN_GET_DST_ADDR(id)          ((uint8_t)(((id) >> 16) & 0xFFU))
#define CAN_GET_SRC_ADDR(id)          ((uint8_t)(((id) >> 8)  & 0xFFU))

void CAN_SendAck(uint16_t cmd_code);
void CAN_SendNack(uint16_t cmd_code, uint16_t error_code);
void CAN_SendDone(uint16_t cmd_code, uint8_t target_id);
void CAN_SendData(uint16_t cmd_code,
                  uint8_t sequence_info,
                  const uint8_t *data,
                  uint8_t len);

#endif /* INC_CAN_PROTOCOL_H_ */
