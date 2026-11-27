/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM2 three-phase PWM generation for the DRV8313.
  *
  * TIM2 runs from the 64 MHz timer clock with PSC = 0 and ARR = 1280,
  * giving a ~50 kHz center-aligned-free (edge aligned) PWM.  50 kHz keeps
  * the current ripple low and is still compatible with the DRV8313.
  ******************************************************************************
  */
#ifndef __TIM_H
#define __TIM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define MOTOR_PWM_PERIOD   1280u

extern TIM_HandleTypeDef htim2;

void MX_TIM2_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H */