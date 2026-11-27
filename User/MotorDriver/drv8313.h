/**
  ******************************************************************************
  * @file    drv8313.h
  * @brief   DRV8313 three-phase gate driver interface.
  *
  * Wiring (schematic):
  *   PA0 -> IN1, PA1 -> IN2, PA2 -> IN3   (TIM2 CH1/CH2/CH3)
  *   PA4 -> EN1/EN2/EN3 (tied together)  (high = enabled)
  *   FAULT# is not routed to the MCU on this board.
  ******************************************************************************
  */
#ifndef __DRV8313_H
#define __DRV8313_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** @brief Initialise TIM2 PWM and leave the power stage disabled. */
void Drv8313_Init(void);

/** @brief Enable/disable all three half bridges (DRV_EN pin). */
void Drv8313_Enable(uint8_t enable);

/** @brief Current enable state (1 = power stage on). */
uint8_t Drv8313_IsEnabled(void);

/**
  * @brief  Set the three phase duties.
  * @param  a,b,c  Duty in [0.0, 1.0].  0.5 on all phases is the zero vector.
  */
void Drv8313_SetDuty(float a, float b, float c);

/** @brief Emergency stop: zero vector, then disable the driver. */
void Drv8313_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* __DRV8313_H */