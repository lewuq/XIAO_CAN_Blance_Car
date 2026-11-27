/**
  ******************************************************************************
  * @file    drv8313.c
  * @brief   DRV8313 three-phase gate driver.
  ******************************************************************************
  */
#include "drv8313.h"
#include "tim.h"
#include "foc_utils.h"
#include "app_config.h"

static uint8_t drv_enabled = 0u;

static uint32_t duty_to_compare(float duty)
{
    duty = _constrain(duty, 0.0f, 1.0f);
    return (uint32_t)(duty * (float)MOTOR_PWM_PERIOD + 0.5f);
}

void Drv8313_Init(void)
{
    /* TIM2 PWM start, channels at 0 % duty. */
    MX_TIM2_Init();

    /* Apply the zero vector before enabling anything. */
    Drv8313_SetDuty(0.5f, 0.5f, 0.5f);
    Drv8313_Enable(0u);
}

void Drv8313_Enable(uint8_t enable)
{
    if (enable != 0u)
    {
        HAL_GPIO_WritePin(APP_DRV_EN_PORT, APP_DRV_EN_PIN, GPIO_PIN_SET);
        drv_enabled = 1u;
    }
    else
    {
        HAL_GPIO_WritePin(APP_DRV_EN_PORT, APP_DRV_EN_PIN, GPIO_PIN_RESET);
        drv_enabled = 0u;
    }
}

uint8_t Drv8313_IsEnabled(void)
{
    return drv_enabled;
}

void Drv8313_SetDuty(float a, float b, float c)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, duty_to_compare(a));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty_to_compare(b));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, duty_to_compare(c));
}

void Drv8313_Stop(void)
{
    Drv8313_SetDuty(0.5f, 0.5f, 0.5f);
    Drv8313_Enable(0u);
}