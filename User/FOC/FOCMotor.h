/**
  ******************************************************************************
  * @file    FOCMotor.h
  * @brief   Motion/torque control types and shared FOC state.
  ******************************************************************************
  */
#ifndef __FOCMOTOR_H
#define __FOCMOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_utils.h"

/** Motion control strategy. */
typedef enum
{
    Type_torque = 0,            /* direct voltage / torque command          */
    Type_velocity,              /* closed-loop speed                        */
    Type_angle,                 /* closed-loop position                     */
    Type_velocity_openloop,     /* sensorless, forced voltage vector        */
    Type_angle_openloop         /* sensorless, forced angle                 */
} MotionControlType;

/** Torque control strategy (only voltage mode is implemented here). */
typedef enum
{
    Type_voltage = 0,
    Type_dc_current,
    Type_foc_current
} TorqueControlType;

extern TorqueControlType torque_controller;
extern MotionControlType controller;

extern float shaft_angle;        /* [rad]                                  */
extern float electrical_angle;   /* [rad]                                  */
extern float shaft_velocity;     /* [rad/s]                                */
extern float current_sp;
extern float shaft_velocity_sp;
extern float shaft_angle_sp;

extern DQVoltage_s voltage;
extern DQCurrent_s current;

extern float sensor_offset;
extern float zero_electric_angle;

extern float target;             /* mode-dependent set-point                */

float shaftAngle(void);
float electricalAngle(void);

#ifdef __cplusplus
}
#endif

#endif /* __FOCMOTOR_H */