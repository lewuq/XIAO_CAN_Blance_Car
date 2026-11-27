/**
  ******************************************************************************
  * @file    motor_app.h
  * @brief   Application layer: mode arbitration, control loops, commands.
  ******************************************************************************
  */
#ifndef __MOTOR_APP_H
#define __MOTOR_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_types.h"
#include "FlashStorage.h"

extern MotorState  g_motor;
extern MotorParams g_params;
extern DeviceConfig g_config;

/** 1 while a CAN host must keep streaming commands (dead-man timer). */
extern uint8_t g_cmd_watchdog;

/**
  * @brief  Load parameters, initialise the FOC stack and start in DISABLED.
  *         Call after HAL, clocks and the peripherals are initialised.
  */
void MotorApp_Init(void);

/** @brief Main application loop: FOC, 1 kHz control, UART and CAN. */
void MotorApp_Loop(void);

/**
  * @brief  Apply a mode/target command.
  * @param  mode     MotorMode (0..4)
  * @param  flags    CMD_FLAG_xxx
  * @param  value    Mode dependent target (V, rad/s or rad)
  * @param  from_can 1 = arm the command watchdog, 0 = local UART command
  */
AppResult MotorApp_ApplyCommand(uint8_t mode, uint8_t flags, float value,
                           uint8_t from_can);

AppResult MotorApp_SetMode(MotorMode mode, uint8_t persist);
AppResult MotorApp_Enable(uint8_t enable);
void MotorApp_Stop(void);
void MotorApp_LatchStop(void);
AppResult MotorApp_ClearFault(void);
AppResult MotorApp_SetZero(void);
AppResult MotorApp_SaveParams(void);
AppResult MotorApp_LoadDefaults(void);

AppResult MotorApp_SetNodeId(uint8_t id, uint8_t persist);

int  MotorApp_SetPolePairs(int32_t poles, uint8_t persist);
int  MotorApp_SetLimits(float voltage, float velocity, uint8_t persist);
int  MotorApp_SetGains(float kp, float ki, float pos_kp, uint8_t persist);
int  MotorApp_SetRatchetParams(float step, float stiffness, float damping,
                               uint8_t persist);

/** @brief Begin interruptible rotor alignment, serviced by MotorApp_Loop. */
AppResult MotorApp_RequestCalibration(void);

/** @brief Reset the MCU (delayed by the caller if an ACK must be sent). */
void MotorApp_Reboot(void);

uint8_t MotorApp_IsCalibrated(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_APP_H */
