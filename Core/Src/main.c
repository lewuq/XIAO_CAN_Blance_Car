/**
  ******************************************************************************
  * @file    main.c
  * @brief   CAN BLDC driver - entry point.
  *
  * Board: STM32F103C6T6 + DRV8313 + AS5600 + TJA1050
  *
  *   PA0/PA1/PA2  TIM2_CH1/2/3 -> DRV8313 IN1/IN2/IN3
  *   PA4          DRV_EN       -> DRV8313 EN1/EN2/EN3
  *   PA3          KEY          (active low)
  *   PC13         LED          (active low)
  *   PB6/PB7      SCL/SDA      -> AS5600 (bit-banged I2C)
  *   PA9/PA10     USART1 TX/RX -> host console, 115200 8N1
  *   PA11/PA12    CAN_RX/TX    -> TJA1050, 1 Mbit/s
  ******************************************************************************
  */
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "can.h"
#include "usart.h"
#include "i2c.h"
#include "app_config.h"
#include "motor_app.h"

static void key_task(void);
static void led_task(void);
static void watchdog_start(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_CAN_Init();
    MX_USART1_UART_Init();   /* also arms the RX interrupt */
    I2C_Soft_Init();

    /* Loads flash parameters, brings up TIM2 PWM and the AS5600, and leaves
     * the power stage disabled. */
    MotorApp_Init();
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
    {
        MotorApp_LatchStop();
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    watchdog_start();

    LED_OFF();
    UART_Printf("\r\nCAN_BLDC_Driver ready, type HELP\r\n");

    for (;;)
    {
        MotorApp_Loop();
        key_task();
        led_task();
        IWDG->KR = 0xAAAAu;
    }
}

/* ------------------------------------------------------------------------- */
/* System clock                                                              */
/* ------------------------------------------------------------------------- */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    /* HSI/2 = 4 MHz, PLL x16 = 64 MHz. */
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;

    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
    {
        Error_Handler();
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;    /* 32 MHz, CAN needs <= 36 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;    /* 64 MHz                     */

    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ------------------------------------------------------------------------- */
/* Housekeeping                                                              */
/* ------------------------------------------------------------------------- */

/**
  * @brief  PC13 LED pattern.
  *         off  = disabled, on = enabled, blinking = fault.
  */
static void led_task(void)
{
    static uint32_t last_ms = 0;
    uint32_t now = HAL_GetTick();
    uint32_t period;

    if (g_motor.fault != 0u)
    {
        period = 100u;          /* fast blink on fault */
    }
    else if (g_motor.enabled != 0u)
    {
        period = 0u;            /* solid on while running */
    }
    else
    {
        period = 500u;          /* slow heartbeat while idle */
    }

    if (period == 0u)
    {
        LED_ON();
        last_ms = now;
    }
    else if ((now - last_ms) >= period)
    {
        LED_TOGGLE();
        last_ms = now;
    }
}

/**
  * @brief  KEY on PA3: short press = stop, hold 3 s = calibration.
  */
static void key_task(void)
{
    static uint8_t  down = 0;
    static uint32_t press_ms = 0;

    uint8_t now = KEY_PRESSED();

    if ((now != 0u) && (down == 0u))
    {
        down     = 1u;
        press_ms = HAL_GetTick();
        if (g_motor.enabled != 0u || (g_motor.status & STATUS_CALIBRATING) != 0u)
        {
            MotorApp_LatchStop();
        }
    }
    else if ((now == 0u) && (down != 0u))
    {
        uint32_t held = HAL_GetTick() - press_ms;

        down = 0u;

        if (held >= 3000u)
        {
            MotorApp_RequestCalibration();
        }
        else if (held >= 30u)
        {
            MotorApp_LatchStop();
        }
    }
    else
    {
        /* no edge */
    }
}

/* ------------------------------------------------------------------------- */
/* Fatal error                                                               */
/* ------------------------------------------------------------------------- */
void Motor_EmergencyDisable(void)
{
    /* Safe before GPIO initialisation too. Reset the output latch first. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    APP_DRV_EN_PORT->BRR = APP_DRV_EN_PIN;
    __DSB();
}

static void watchdog_start(void)
{
    /* LSI nominally 40 kHz: 250 ticks at /32 gives about 200 ms. */
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 3u;
    IWDG->RLR = 249u;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0u)
    {
        /* A watchdog reset bounds this wait if the update never completes. */
    }
    IWDG->KR = 0xAAAAu;
}

void Error_Handler(void)
{
    __disable_irq();
    Motor_EmergencyDisable();

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        for (volatile uint32_t i = 0; i < 400000u; i++)
        {
            __NOP();
        }
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif
