/**
  ******************************************************************************
  * @file    can_protocol.h
  * @brief   Classic CAN (11-bit ID) protocol for the BLDC driver.
  *
  * Frame map
  *   0x000              broadcast stop
  *   0x100 + id (1..8)  legacy feedback / legacy torque command
  *   0x300 + id         command frame (8 bytes)
  *   0x400 + id         feedback frame (8 bytes)
  *   0x500 + id         configuration frame (8 bytes)
  *
  * Command frame
  *   [0] mode   [1] flags   [2] seq   [3] checksum
  *   [4..7] float payload (little endian IEEE-754)
  *   checksum = b0 ^ b1 ^ b2 ^ b4 ^ b5 ^ b6 ^ b7
  *
  * Feedback frame
  *   [0] mode  [1] status  [2] fault  [3] seq
  *   [4..5] int16 angle [0.01 rad]   [6..7] int16 speed [0.1 rad/s]
  ******************************************************************************
  */
#ifndef __CAN_PROTOCOL_H
#define __CAN_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* Configuration commands (byte 0 of a 0x500+id frame). */
#define CAN_CFG_SET_ID          0x01u
#define CAN_CFG_SET_MODE        0x02u
#define CAN_CFG_SAVE            0x03u
#define CAN_CFG_FACTORY_RESET   0x04u
#define CAN_CFG_REBOOT          0x05u
#define CAN_CFG_SET_LIMITS      0x06u
#define CAN_CFG_SET_GAINS       0x07u
#define CAN_CFG_SET_RATCHET     0x08u
#define CAN_CFG_ZERO            0x09u
#define CAN_CFG_CALIBRATE       0x0Au
#define CAN_CFG_CLEAR_FAULT     0x0Bu
#define CAN_CFG_SET_POLES       0x0Cu
#define CAN_CFG_ACK             0x80u

/* ACK status codes. */
#define CAN_ACK_OK              0u
#define CAN_ACK_BAD_ID          1u
#define CAN_ACK_BAD_CHECKSUM    2u
#define CAN_ACK_BAD_ARG         3u
#define CAN_ACK_FLASH_FAIL      4u
#define CAN_ACK_BUSY            5u

/** @brief Configure the filters, start CAN1 and latch the node id. */
void CanProtocol_Init(uint8_t node_id);

/** @brief Poll RX FIFO and emit periodic feedback.  Call from the main loop. */
void CanProtocol_Process(void);

/** @brief Send one feedback frame immediately. */
void CanProtocol_SendFeedback(void);

/** @brief Change the node id used for filtering and transmit (RAM only). */
void CanProtocol_SetNodeId(uint8_t node_id);

uint8_t CanProtocol_GetNodeId(void);
uint8_t CanProtocol_IsResetPending(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_PROTOCOL_H */
