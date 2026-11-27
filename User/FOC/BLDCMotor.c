/**
  ******************************************************************************
  * @file    BLDCMotor.c
  * @brief   FOC core: sensor angle -> electrical angle -> SVPWM.
  *
  * Only voltage/torque control is implemented (no current sensing on this
  * board).  The SVPWM section follows the well-known SimpleFOC formulation.
  ******************************************************************************
  */
#include "BLDCMotor.h"
#include "foc_utils.h"
#include "MagneticSensor.h"
#include "drv8313.h"
#include "tim.h"
#include "app_config.h"
#include <math.h>

long  sensor_direction      = Direction_UNKNOWN;
int   pole_pairs            = MOTOR_POLE_PAIRS_DEFAULT;
float voltage_power_supply  = MOTOR_VOLTAGE_SUPPLY;
float voltage_limit         = MOTOR_VOLTAGE_LIMIT;
float voltage_sensor_align  = 3.0f;
float velocity_limit        = MOTOR_VELOCITY_LIMIT;
unsigned long open_loop_timestamp = 0u;

static uint8_t  foc_ready        = 0u;
static float    open_loop_angle  = 0.0f;
static uint32_t open_loop_last_us = 0u;

void Motor_init(void)
{
    pole_pairs           = MOTOR_POLE_PAIRS_DEFAULT;
    sensor_direction     = Direction_UNKNOWN;
    voltage_power_supply = MOTOR_VOLTAGE_SUPPLY;
    voltage_limit        = MOTOR_VOLTAGE_LIMIT;
    velocity_limit       = MOTOR_VELOCITY_LIMIT;

    voltage_sensor_align = 0.6f * voltage_limit;
    if (voltage_sensor_align > voltage_limit)
    {
        voltage_sensor_align = voltage_limit;
    }

    voltage.d = 0.0f;
    voltage.q = 0.0f;
    current.d = 0.0f;
    current.q = 0.0f;

    sensor_offset        = 0.0f;
    zero_electric_angle  = 0.0f;
    controller           = Type_torque;
    torque_controller    = Type_voltage;
    foc_ready            = 0u;

    /* TIM2 PWM (via the driver) and the AS5600. */
    Drv8313_Init();
    MagneticSensor_Init();

    FOC_TimeInit();
    open_loop_angle   = 0.0f;
    open_loop_last_us = FOC_Micros();
    open_loop_timestamp = HAL_GetTick();
}

void Motor_InitFOC(void)
{
    (void)MagneticSensor_Update();

    shaft_angle      = shaftAngle();
    electrical_angle = electricalAngle();

    open_loop_angle   = electrical_angle;
    open_loop_last_us = FOC_Micros();

    voltage.q = 0.0f;
    voltage.d = 0.0f;

    foc_ready = 1u;
}

void loopFOC(void)
{
    if (foc_ready == 0u)
    {
        return;
    }

    if (controller == Type_angle_openloop)
    {
        /* Sensorless position: hold the commanded mechanical angle. */
        shaft_angle      = target;
        electrical_angle = _normalizeAngle(target * (float)pole_pairs);
    }
    else if (controller == Type_velocity_openloop)
    {
        /* Sensorless speed: integrate the commanded speed into an angle. */
        uint32_t now_us = FOC_Micros();
        uint32_t dt_us  = now_us - open_loop_last_us;
        open_loop_last_us = now_us;

        /* Clamp after a long stall (flash write, debugger halt). */
        if (dt_us > 100000u)
        {
            dt_us = 100000u;
        }

        float dt = (float)dt_us * 0.000001f;
        open_loop_angle = _normalizeAngle(open_loop_angle
                          + target * (float)pole_pairs * dt);

        shaft_angle      = open_loop_angle / (float)pole_pairs;
        electrical_angle = open_loop_angle;
    }
    else
    {
        /* Closed loop: refresh the AS5600 and the electrical angle. */
        if (MagneticSensor_Update() != 0)
        {
            /* Sensor lost: apply the zero vector and let the safety layer
             * latch the fault and disable the driver. */
            setPhaseVoltage(0.0f, 0.0f, electrical_angle);
            return;
        }
        shaft_angle      = shaftAngle();
        electrical_angle = electricalAngle();
    }

    setPhaseVoltage(voltage.q, voltage.d, electrical_angle);
}

void setTargetVoltage(float new_target)
{
    voltage.q = _constrain(new_target, -voltage_limit, voltage_limit);
}

void setPhaseVoltage(float Uq, float Ud, float angle_el)
{
    /* Ud is reserved for future current control; this board has no current
     * sense amplifiers, so the voltage vector is always aligned with q. */
    (void)Ud;

    if (!isfinite(Uq) || !isfinite(angle_el) ||
        (angle_el < -_2PI) || (angle_el > _2PI))
    {
        Motor_SetEnabled(0u);
        return;
    }

    float Uout = Uq / voltage_power_supply;

    /* The look-up table based sine needs an angle in [0, 2*pi).  Adding
     * pi/2 rotates the voltage vector onto the q axis. */
    angle_el = _normalizeAngle(angle_el + _PI_2);

    /* Linear SVPWM range: |U| <= Vbus/sqrt(3). */
    Uout = _constrain(Uout, -_1_SQRT3, _1_SQRT3);

    uint32_t sector = (uint32_t)(angle_el / _PI_3);
    if (sector > 5u)
    {
        sector = 5u;
    }
    sector += 1u;   /* 1..6 */

    float T1 = _SQRT3 * _sin((float)sector * _PI_3 - angle_el) * Uout;
    float T2 = _SQRT3 * _sin(angle_el - (float)(sector - 1u) * _PI_3) * Uout;
    float T0 = 1.0f - T1 - T2;

    float Ta;
    float Tb;
    float Tc;

    switch (sector)
    {
    case 1u:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;
    case 2u:
        Ta = T1 + T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;
    case 3u:
        Ta = T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T2 + T0 * 0.5f;
        break;
    case 4u:
        Ta = T0 * 0.5f;
        Tb = T1 + T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;
    case 5u:
        Ta = T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;
    case 6u:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T0 * 0.5f;
        break;
    default:
        Ta = 0.5f;
        Tb = 0.5f;
        Tc = 0.5f;
        break;
    }

    Drv8313_SetDuty(Ta, Tb, Tc);
}

void Motor_SetEnabled(uint8_t enable)
{
    if (enable != 0u)
    {
        Drv8313_SetDuty(0.5f, 0.5f, 0.5f);
        Drv8313_Enable(1u);
    }
    else
    {
        Drv8313_Enable(0u);
        voltage.q = 0.0f;
        Drv8313_SetDuty(0.5f, 0.5f, 0.5f);
    }
}

uint8_t Motor_IsEnabled(void)
{
    return Drv8313_IsEnabled();
}

uint8_t Motor_IsReady(void)
{
    return foc_ready;
}
