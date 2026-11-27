/**
  ******************************************************************************
  * @file    can.c
  * @brief   CAN1 peripheral initialisation.
  ******************************************************************************
  */
#include "can.h"

CAN_HandleTypeDef hcan;

void MX_CAN_Init(void)
{
    hcan.Instance                  = CAN1;
    hcan.Init.Prescaler            = 2;                 /* 32 MHz / 2 = 16 MHz */
    hcan.Init.Mode                 = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth        = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1             = CAN_BS1_11TQ;
    hcan.Init.TimeSeg2             = CAN_BS2_4TQ;       /* 16 TQ total        */
    hcan.Init.TimeTriggeredMode    = DISABLE;
    hcan.Init.AutoBusOff           = ENABLE;            /* recover from bus-off */
    hcan.Init.AutoWakeUp           = DISABLE;
    hcan.Init.AutoRetransmission   = DISABLE;          /* NART: never block a mailbox */
    hcan.Init.ReceiveFifoLocked    = DISABLE;
    hcan.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&hcan) != HAL_OK)
    {
        Error_Handler();
    }
}