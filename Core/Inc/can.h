/**
  ******************************************************************************
  * @file    can.h
  * @brief   CAN1 peripheral initialisation (classic CAN, 1 Mbit/s).
  *
  * Bit timing with APB1 = 32 MHz:
  *   prescaler = 2  -> 16 MHz time quanta clock
  *   BS1 = 11 TQ, BS2 = 4 TQ, SJW = 1 TQ  -> 16 TQ per bit
  *   16 MHz / 16 = 1 Mbit/s
  ******************************************************************************
  */
#ifndef __CAN_H
#define __CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern CAN_HandleTypeDef hcan;

void MX_CAN_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H */