/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   On-board GPIO: status LED and user key.
  *
  * Pin map (from the schematic, STM32F103C6T6 / LQFP48):
  *   PC13 : LED      (active low)
  *   PA3  : KEY      (active low, internal pull-up)
  *   PA4  : DRV_EN   (high = DRV8313 enabled)
  *   PB6  : SCL      (soft I2C to AS5600)
  *   PB7  : SDA      (soft I2C to AS5600)
  *   PA0  : PWM1     (TIM2_CH1 -> DRV8313 IN1)
  *   PA1  : PWM2     (TIM2_CH2 -> DRV8313 IN2)
  *   PA2  : PWM3     (TIM2_CH3 -> DRV8313 IN3)
  ******************************************************************************
  */
#ifndef __GPIO_H
#define __GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "app_config.h"

void MX_GPIO_Init(void);

/* Convenience helpers ------------------------------------------------ */
#define LED_ON()      HAL_GPIO_WritePin(APP_LED_PORT, APP_LED_PIN, GPIO_PIN_RESET)
#define LED_OFF()     HAL_GPIO_WritePin(APP_LED_PORT, APP_LED_PIN, GPIO_PIN_SET)
#define LED_TOGGLE()  HAL_GPIO_TogglePin(APP_LED_PORT, APP_LED_PIN)

#define KEY_PRESSED() (HAL_GPIO_ReadPin(APP_KEY_PORT, APP_KEY_PIN) == GPIO_PIN_RESET)

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H */