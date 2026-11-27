/**
  ******************************************************************************
  * @file    main.h
  * @brief   Application entry point, clock tree and error handler.
  ******************************************************************************
  */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

/**
  * @brief  System clock configuration.
  *
  * HSI (8 MHz) / 2 -> PLL x16 -> SYSCLK 64 MHz, AHB 64 MHz, APB1 32 MHz,
  * APB2 64 MHz.  The board also has an 8 MHz crystal, but running from
  * HSI keeps the firmware independent of the crystal population.
  */
void SystemClock_Config(void);

/** @brief Fatal error: stop the motor and blink the LED forever. */
void Error_Handler(void);
void Motor_EmergencyDisable(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
