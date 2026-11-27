/**
  ******************************************************************************
  * @file    BLDCMotor.h
  * @brief   BLDC motor model, FOC loop and SVPWM output.
  ******************************************************************************
  */
#ifndef __BLDCMOTOR_H
#define __BLDCMOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "FOCMotor.h"

/** Sensor / rotation direction. */
typedef enum
{
    Direction_CCW     = -1,
    Direction_UNKNOWN = 0,
    Direction_CW      = 1
} Direction;

extern long  sensor_direction;
extern int   pole_pairs;
extern float voltage_power_supply;
extern float voltage_limit;
extern float voltage_sensor_align;
extern float velocity_limit;
extern unsigned long open_loop_timestamp;

/** @brief Initialise the driver, sensor and default parameters. */
void Motor_init(void);

/** @brief Read the sensor, latch the electrical angle and enable the driver. */
void Motor_InitFOC(void);

/** @brief High frequency FOC loop.  Call continuously from the main loop. */
void loopFOC(void);

/** @brief Set the q-axis voltage set-point (clamped to voltage_limit). */
void setTargetVoltage(float new_target);

/* Backwards compatible alias for the reference firmware's spelling. */
#define setTargetVotage setTargetVoltage

/** @brief Inverse Park + SVPWM, writes the three TIM2 compare values. */
void setPhaseVoltage(float Uq, float Ud, float angle_el);

/** @brief Enable/disable the DRV8313 power stage. */
void Motor_SetEnabled(uint8_t enable);

/** @brief 1 if the DRV8313 is enabled. */
uint8_t Motor_IsEnabled(void);

/** @brief True after Motor_InitFOC() has run. */
uint8_t Motor_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif /* __BLDCMOTOR_H */