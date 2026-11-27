/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Cortex-M3 and peripheral interrupt handlers.
  ******************************************************************************
  */
#include "main.h"
#include "stm32f1xx_it.h"
#include "can.h"
#include "usart.h"

/* --------------------------- Cortex-M3 exceptions ----------------------- */
void NMI_Handler(void)
{
    Motor_EmergencyDisable();
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    Motor_EmergencyDisable();
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    Motor_EmergencyDisable();
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    Motor_EmergencyDisable();
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    Motor_EmergencyDisable();
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
    HAL_SYSTICK_IRQHandler();
}

/* --------------------------- Peripheral interrupts ---------------------- */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan);
}

/* The startup file shipped with this project still uses the legacy CMSIS
 * vector name for the shared USB / CAN RX0 interrupt.  Forward it so the
 * table entry reaches the handler above. */
void USB_LP_CAN_RX0_IRQHandler(void);
void USB_LP_CAN_RX0_IRQHandler(void)
{
    USB_LP_CAN1_RX0_IRQHandler();
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}
