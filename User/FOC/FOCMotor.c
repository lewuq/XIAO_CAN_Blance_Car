/**
  ******************************************************************************
  * @file    FOCMotor.c
  * @brief   Mechanical/electrical angle conversion and shared state.
  ******************************************************************************
  */
#include "FOCMotor.h"
#include "BLDCMotor.h"
#include "MagneticSensor.h"

float shaft_angle        = 0.0f;
float electrical_angle   = 0.0f;
float shaft_velocity     = 0.0f;
float current_sp         = 0.0f;
float shaft_velocity_sp  = 0.0f;
float shaft_angle_sp     = 0.0f;

DQVoltage_s voltage      = {0.0f, 0.0f};
DQCurrent_s current      = {0.0f, 0.0f};

TorqueControlType torque_controller = Type_voltage;
MotionControlType controller        = Type_torque;

float sensor_offset       = 0.0f;
float zero_electric_angle = 0.0f;
float target              = 0.0f;

float shaftAngle(void)
{
    /* The direction and the mounting offset are applied here so that every
     * higher layer works in a consistent rotor coordinate system. */
    return ((float)sensor_direction * getAngle()) - sensor_offset;
}

float electricalAngle(void)
{
    return _normalizeAngle(((shaft_angle + sensor_offset) * (float)pole_pairs)
                           - zero_electric_angle);
}