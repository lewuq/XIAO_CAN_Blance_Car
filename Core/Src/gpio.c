/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   Board GPIO initialisation (LED, key, driver enable).
  ******************************************************************************
  */
#include "gpio.h"

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable all GPIO port clocks (A/B/C are used on this board). */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* PC13 - status LED, active low.  Start with the LED off. */
    HAL_GPIO_WritePin(APP_LED_PORT, APP_LED_PIN, GPIO_PIN_SET);
    GPIO_InitStruct.Pin   = APP_LED_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(APP_LED_PORT, &GPIO_InitStruct);

    /* PA4 - DRV8313 enable (EN1/EN2/EN3 are tied together).
     * Low at reset, so the power stage is disabled until the firmware
     * explicitly enables it. */
    HAL_GPIO_WritePin(APP_DRV_EN_PORT, APP_DRV_EN_PIN, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin   = APP_DRV_EN_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(APP_DRV_EN_PORT, &GPIO_InitStruct);

    /* PA3 - user key, active low with the internal pull-up. */
    GPIO_InitStruct.Pin  = APP_KEY_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(APP_KEY_PORT, &GPIO_InitStruct);

    /* PB6/PB7 are configured by I2C_Soft_Init(). */
}