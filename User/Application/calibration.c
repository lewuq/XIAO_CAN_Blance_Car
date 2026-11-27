/** Rotor alignment while the normal command and safety loops remain active. */
#include "calibration.h"
#include "motor_app.h"
#include "app_config.h"
#include "BLDCMotor.h"
#include "FOCMotor.h"
#include "MagneticSensor.h"
#include "foc_utils.h"
#include "safety.h"
#include "usart.h"

#define CAL_SETTLE_MS       100u
#define CAL_ALIGN_MS       1500u
#define CAL_MAX_ERROR_RAD  0.30f

typedef enum { CAL_IDLE, CAL_SETTLE, CAL_ALIGN_ZERO, CAL_ALIGN_QUARTER } CalStage;

static CalStage stage;
static uint32_t stage_started_ms;
static float zero_sample;

uint8_t Calibration_IsActive(void)
{
    return (stage != CAL_IDLE) ? 1u : 0u;
}

void Calibration_Start(uint32_t now)
{
    stage = CAL_SETTLE;
    stage_started_ms = now;
}

void Calibration_Cancel(void)
{
    stage = CAL_IDLE;
}

static void calibration_fail(uint8_t fault)
{
    Safety_SetFault(fault);
    UART_Printf("CAL: FAILED (fault 0x%02x)\r\n", (unsigned int)fault);
}

void Calibration_Update(uint32_t now)
{
    if (stage == CAL_IDLE)
    {
        return;
    }

    if (MagneticSensor_IsOk() == 0u)
    {
        calibration_fail(FAULT_SENSOR);
        return;
    }

    uint32_t elapsed = now - stage_started_ms;
    if (stage == CAL_SETTLE)
    {
        if (elapsed >= CAL_SETTLE_MS)
        {
            /* setPhaseVoltage adds pi/2, so -pi/2 applies the zero-angle vector. */
            Motor_SetEnabled(1u);
            setPhaseVoltage(voltage_sensor_align, 0.0f, -_PI_2);
            stage = CAL_ALIGN_ZERO;
            stage_started_ms = now;
        }
        return;
    }

    if (elapsed < CAL_ALIGN_MS)
    {
        return;
    }

    if (stage == CAL_ALIGN_ZERO)
    {
        zero_sample = getAngle();
        setPhaseVoltage(voltage_sensor_align, 0.0f, 0.0f);
        stage = CAL_ALIGN_QUARTER;
        stage_started_ms = now;
        return;
    }

    float sample = getAngle();
    float delta = _normalizeAngle(sample - zero_sample + _PI) - _PI;
    float travel = ((delta < 0.0f) ? -delta : delta) * (float)pole_pairs;
    MotorApp_Stop();

    if ((travel < (_PI_2 - CAL_MAX_ERROR_RAD)) ||
        (travel > (_PI_2 + CAL_MAX_ERROR_RAD)))
    {
        calibration_fail(FAULT_CALIBRATION);
        return;
    }

    MotorParams calibrated = g_params;
    calibrated.sensor_direction = (delta > 0.0f) ? Direction_CW : Direction_CCW;
    calibrated.zero_electric_angle =
        _normalizeAngle((float)calibrated.sensor_direction * sample *
                        (float)pole_pairs - _PI_2);
    calibrated.sensor_offset = 0.0f;

    if (Flash_SaveMotorParams(&calibrated) != 0)
    {
        calibration_fail(FAULT_CALIBRATION);
        return;
    }

    g_params = calibrated;
    sensor_direction = calibrated.sensor_direction;
    sensor_offset = calibrated.sensor_offset;
    zero_electric_angle = calibrated.zero_electric_angle;
    g_motor.calibrated = 1u;
    Motor_InitFOC();
    UART_Printf("CAL: OK\r\n");
}
