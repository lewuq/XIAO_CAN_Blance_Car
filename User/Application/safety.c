/** Runtime supervision. Faults stay latched until acknowledged. */
#include "safety.h"
#include "motor_app.h"
#include "app_config.h"
#include "FOCMotor.h"
#include "BLDCMotor.h"

static uint32_t stall_started_ms;
static uint8_t stall_active;

void Safety_Init(void)
{
    stall_active = 0u;
}

void Safety_SetFault(uint8_t fault)
{
    MotorApp_Stop();
    g_motor.fault |= fault;
    g_motor.status |= STATUS_FAULT;
}

void Safety_ClearFault(void)
{
    g_motor.fault = 0u;
    g_motor.status &= (uint8_t)~STATUS_FAULT;
    Safety_Init();
}

uint8_t Safety_HasFault(void)
{
    return (g_motor.fault != 0u) ? 1u : 0u;
}

void Safety_Update(uint32_t now)
{
    if (g_motor.fault != 0u)
    {
        return;
    }

    if ((g_motor.sensor_ok == 0u) &&
        ((now - g_motor.last_sensor_ms) >= APP_SENSOR_TIMEOUT_MS))
    {
        Safety_SetFault(FAULT_SENSOR);
        return;
    }

    if ((g_cmd_watchdog != 0u) &&
        ((now - g_motor.last_cmd_ms) >= APP_CMD_TIMEOUT_MS))
    {
        MotorApp_Stop();
        g_motor.status |= STATUS_OFFLINE;
        return;
    }

    float target = g_motor.target;
    float velocity = shaft_velocity;
    float applied = voltage.q;
    if ((g_motor.mode != MOTOR_MODE_VELOCITY) || (Motor_IsEnabled() == 0u) ||
        ((target <= APP_STALL_VELOCITY) && (target >= -APP_STALL_VELOCITY)) ||
        ((velocity >= APP_STALL_VELOCITY) || (velocity <= -APP_STALL_VELOCITY)) ||
        ((applied <= APP_STALL_VOLTAGE) && (applied >= -APP_STALL_VOLTAGE)))
    {
        stall_active = 0u;
        return;
    }

    if (stall_active == 0u)
    {
        stall_active = 1u;
        stall_started_ms = now;
    }
    else if ((now - stall_started_ms) >= APP_STALL_TIMEOUT_MS)
    {
        Safety_SetFault(FAULT_STALL);
    }
}
