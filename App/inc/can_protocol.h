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
#define CAN_DYNAMIC_NODE_ID_MIN       0x02U
#define CAN_DYNAMIC_NODE_ID_MAX       0x7FU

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
#define CAN_CMD_PHOTOMETER_GET_WAVELENGTHS  0x0403U

/* Photometer wavelength mask bits */
#define CAN_PHOTOMETER_WL_340_MASK          0x01U
#define CAN_PHOTOMETER_WL_405_MASK          0x02U
#define CAN_PHOTOMETER_WL_450_MASK          0x04U
#define CAN_PHOTOMETER_WL_510_MASK          0x08U
#define CAN_PHOTOMETER_WL_546_MASK          0x10U
#define CAN_PHOTOMETER_WL_578_MASK          0x20U
#define CAN_PHOTOMETER_WL_630_MASK          0x40U
#define CAN_PHOTOMETER_WL_670_MASK          0x80U
#define CAN_PHOTOMETER_WL_ALL_MASK          0xFFU

/* Common NACK error codes */
#define CAN_ERR_NONE                  0x0000U
#define CAN_ERR_UNKNOWN_CMD           0x0001U
#define CAN_ERR_INVALID_DEVICE_ID     0x0002U
#define CAN_ERR_DEVICE_BUSY           0x0003U
#define CAN_ERR_INVALID_KEY           0x0004U
#define CAN_ERR_FLASH_WRITE           0x0005U
#define CAN_ERR_INVALID_PARAM         0x0006U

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
#define CAN_STATUS_DOMAIN_METRIC_BASE   0x1000U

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
void CAN_SendDone(uint16_t cmd_code, uint8_t device_id);
void CAN_SendData(uint16_t cmd_code,
                  uint8_t sequence_info,
                  const uint8_t *data,
                  uint8_t len);

#endif /* INC_CAN_PROTOCOL_H_ */
