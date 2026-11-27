/**
  ******************************************************************************
  * @file    motor_app.c
  * @brief   Application layer: mode arbitration, control loops and console.
  *
  * Timing:
  *   loopFOC()        runs when the main loop has a fresh encoder sample
  *   MotorApp_Loop()  is called from main(), services UART/CAN and the
  *                    1 kHz control/safety tick.
  ******************************************************************************
  */
#include "motor_app.h"
#include "app_config.h"
#include "app_types.h"
#include "BLDCMotor.h"
#include "FOCMotor.h"
#include "MagneticSensor.h"
#include "drv8313.h"
#include "FlashStorage.h"
#include "can_protocol.h"
#include "safety.h"
#include "calibration.h"
#include "usart.h"
#include "tim.h"
#include "main.h"
#include <math.h>

/* ------------------------------------------------------------------------- */
/* Globals                                                                   */
/* ------------------------------------------------------------------------- */
MotorState   g_motor;
MotorParams  g_params;
DeviceConfig g_config;
uint8_t      g_cmd_watchdog = 0u;

/* ------------------------------------------------------------------------- */
/* Private state                                                             */
/* ------------------------------------------------------------------------- */
#define APP_VEL_WINDOW 5u

static float    vel_hist[APP_VEL_WINDOW];
static uint32_t vel_times[APP_VEL_WINDOW];
static uint8_t  vel_hist_idx;
static float    vel_integral;
static uint32_t last_tick_ms;
static uint8_t  line_discard;
static uint8_t  line_len;
static char     line_buf[UART_LINE_SIZE];

/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */
static float absf_local(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* Console messages that can be triggered by a fast CAN host are rate limited
 * so that a mis-configured controller cannot flood the UART. */
static uint32_t last_err_ms;

static void app_error(const char *msg)
{
    uint32_t now = HAL_GetTick();

    if ((last_err_ms == 0u) || ((now - last_err_ms) >= 500u))
    {
        last_err_ms = now;
        UART_Printf("%s\r\n", msg);
    }
}

static void velocity_hist_reset(float angle)
{
    for (uint8_t i = 0u; i < APP_VEL_WINDOW; i++)
    {
        vel_hist[i] = angle;
        vel_times[i] = HAL_GetTick();
    }
    vel_hist_idx = 0u;
    shaft_velocity = 0.0f;
}

/**
  * @brief Velocity PI shared by the speed and position modes.
  *
  * The integral term is clamped so that ki * integral never exceeds the
  * voltage limit, which also gives anti-windup for free.
  */
static float velocity_pi(float target_velocity, float dt)
{
    float kp = g_params.vel_kp;
    float ki = g_params.vel_ki;
    float err = target_velocity - shaft_velocity;

    float integ_max = 0.0f;
    if (ki > 0.001f)
    {
        integ_max = voltage_limit / ki;
    }

    vel_integral += err * dt;
    vel_integral = _constrain(vel_integral, -integ_max, integ_max);

    float u = (kp * err) + (ki * vel_integral);
    return _constrain(u, -voltage_limit, voltage_limit);
}

static void update_velocity_estimate(uint32_t now)
{
    float angle = shaft_angle;
    float old   = vel_hist[vel_hist_idx];

    uint32_t elapsed = now - vel_times[vel_hist_idx];
    vel_times[vel_hist_idx] = now;
    vel_hist[vel_hist_idx] = angle;
    vel_hist_idx = (uint8_t)((vel_hist_idx + 1u) % APP_VEL_WINDOW);

    float raw = (elapsed != 0u) ? (angle - old) / ((float)elapsed * 0.001f) : 0.0f;
    raw = _constrain(raw, -APP_MAX_VELOCITY, APP_MAX_VELOCITY);

    shaft_velocity += APP_VEL_LPF_ALPHA * (raw - shaft_velocity);
    shaft_velocity = _constrain(shaft_velocity, -APP_MAX_VELOCITY, APP_MAX_VELOCITY);
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                            */
/* ------------------------------------------------------------------------- */
void MotorApp_Init(void)
{
    uint8_t params_ok;
    uint8_t config_ok;

    /* Defaults first: a blank or corrupted page must never leave the motor
     * with uninitialised limits. */
    Flash_LoadDefaults(&g_params, &g_config);

    params_ok = (Flash_ReadMotorParams(&g_params) == 0) ? 1u : 0u;
    if (params_ok == 0u)
    {
        Flash_LoadDefaults(&g_params, NULL);
    }

    config_ok = (Flash_ReadDeviceConfig(&g_config) == 0) ? 1u : 0u;
    if (config_ok == 0u)
    {
        Flash_LoadDefaults(NULL, &g_config);
    }

    if ((g_config.node_id < CAN_NODE_ID_MIN) ||
        (g_config.node_id > CAN_NODE_ID_MAX))
    {
        g_config.node_id = CAN_NODE_ID_DEFAULT;
    }

    /* Bring up the power stage (TIM2 PWM), the AS5600 and the FOC state. */
    Motor_init();

    /* Apply the stored motor parameters on top of the compile-time defaults. */
    if ((g_params.pole_pairs >= 1) && (g_params.pole_pairs <= 64))
    {
        pole_pairs = (int)g_params.pole_pairs;
    }
    else
    {
        g_params.pole_pairs = MOTOR_POLE_PAIRS_DEFAULT;
        pole_pairs          = MOTOR_POLE_PAIRS_DEFAULT;
    }

    if ((g_params.voltage_limit >= 0.5f) &&
        (g_params.voltage_limit <= (voltage_power_supply * _1_SQRT3)))
    {
        voltage_limit = g_params.voltage_limit;
    }
    else
    {
        g_params.voltage_limit = MOTOR_VOLTAGE_LIMIT;
        voltage_limit          = MOTOR_VOLTAGE_LIMIT;
    }

    /* Keep the calibration voltage inside the (possibly reduced) limit. */
    voltage_sensor_align = 0.6f * voltage_limit;
    if (voltage_sensor_align > voltage_limit)
    {
        voltage_sensor_align = voltage_limit;
    }

    if ((g_params.velocity_limit >= 1.0f) &&
        (g_params.velocity_limit <= APP_MAX_VELOCITY))
    {
        velocity_limit = g_params.velocity_limit;
    }
    else
    {
        g_params.velocity_limit = MOTOR_VELOCITY_LIMIT;
        velocity_limit          = MOTOR_VELOCITY_LIMIT;
    }

    if (!isfinite(g_params.vel_kp) || !isfinite(g_params.vel_ki) || !isfinite(g_params.pos_kp) || (g_params.vel_kp < 0.0f) || (g_params.vel_ki < 0.0f) ||
        (g_params.pos_kp < 0.0f))
    {
        g_params.vel_kp = APP_VEL_KP_DEFAULT;
        g_params.vel_ki = APP_VEL_KI_DEFAULT;
        g_params.pos_kp = APP_POS_KP_DEFAULT;
    }

    if (!isfinite(g_params.ratchet_step) || !isfinite(g_params.ratchet_stiffness) || !isfinite(g_params.ratchet_damping) || (g_params.ratchet_step < 0.01f) ||
        (g_params.ratchet_stiffness < 0.0f) ||
        (g_params.ratchet_damping < 0.0f))
    {
        g_params.ratchet_step      = APP_RATCHET_STEP_DEFAULT;
        g_params.ratchet_stiffness = APP_RATCHET_STIFFNESS;
        g_params.ratchet_damping   = APP_RATCHET_DAMPING;
    }

    if (isfinite(g_params.zero_electric_angle) &&
        (g_params.zero_electric_angle >= 0.0f) && (g_params.zero_electric_angle < _2PI) &&
        isfinite(g_params.sensor_offset) &&
        ((g_params.sensor_direction == 1) || (g_params.sensor_direction == -1)))
    {
        sensor_direction    = (Direction)g_params.sensor_direction;
        zero_electric_angle = _normalizeAngle(g_params.zero_electric_angle);
        sensor_offset       = g_params.sensor_offset;
        g_motor.calibrated  = 1u;
    }
    else
    {
        /* Keep the encoder available for feedback and calibration, and refuse
         * motion until CAL has been run. */
        sensor_direction    = Direction_CW;
        zero_electric_angle = 0.0f;
        sensor_offset       = 0.0f;
        g_motor.calibrated  = 0u;
        g_params.sensor_direction = Direction_UNKNOWN;
        g_params.zero_electric_angle = 0.0f;
        g_params.sensor_offset = 0.0f;
    }

    Motor_InitFOC();
    Motor_SetEnabled(0u);

    /* Always boot with the bridge disabled. */
    g_motor.mode          = MOTOR_MODE_DISABLED;
    g_motor.target        = 0.0f;
    g_motor.enabled       = 0u;
    g_motor.fault         = 0u;
    g_motor.sensor_ok     = MagneticSensor_IsOk();
    g_motor.last_cmd_ms   = HAL_GetTick();
    g_motor.last_sensor_ms = HAL_GetTick();
    g_motor.status        = (g_motor.sensor_ok != 0u) ? STATUS_SENSOR_OK : 0u;
    if (g_motor.calibrated != 0u)
    {
        g_motor.status |= STATUS_CALIBRATED;
    }

    vel_integral = 0.0f;
    velocity_hist_reset(shaft_angle);
    g_motor.shaft_angle    = shaft_angle;
    g_motor.shaft_velocity = 0.0f;
    g_motor.voltage_q      = 0.0f;

    CanProtocol_Init(g_config.node_id);
    Safety_Init();

    last_tick_ms = HAL_GetTick();
    line_discard = 0u;
    line_len      = 0u;

    UART_Printf("\r\nCAN_BLDC_Driver v%s\r\n", APP_FW_VERSION_STRING);
    UART_Printf("node=%d poles=%d cal=%d\r\n",
                (int)g_config.node_id, pole_pairs, (int)g_motor.calibrated);
}

static void poll_uart(void);
static void process_line(char *line);

/* ------------------------------------------------------------------------- */
/* 1 kHz control and safety tick                                             */
/* ------------------------------------------------------------------------- */
static void control_tick(uint32_t now, uint32_t elapsed_ms)
{
    if ((elapsed_ms > APP_CONTROL_MAX_GAP_MS) || (MagneticSensor_IsOk() == 0u))
    {
        velocity_hist_reset(shaft_angle);
    }
    else
    {
        update_velocity_estimate(now);
    }

    g_motor.shaft_angle    = shaft_angle;
    g_motor.shaft_velocity = shaft_velocity;
    g_motor.sensor_ok      = MagneticSensor_IsOk();
    if (g_motor.sensor_ok != 0u)
    {
        g_motor.last_sensor_ms = now;
    }
    Safety_Update(now);

    if (Motor_IsEnabled() != 0u && Calibration_IsActive() == 0u)
    {
        float dt = (float)elapsed_ms * 0.001f;
        switch (g_motor.mode)
        {
        case MOTOR_MODE_TORQUE:
            setTargetVoltage(g_motor.target);
            break;

        case MOTOR_MODE_VELOCITY:
            voltage.q = velocity_pi(g_motor.target, dt);
            break;

        case MOTOR_MODE_POSITION:
        {
            float err = g_motor.target - shaft_angle;
            float vsp = _constrain(g_params.pos_kp * err, -velocity_limit, velocity_limit);
            voltage.q = velocity_pi(vsp, dt);
            break;
        }

        case MOTOR_MODE_RATCHET:
        {
            float step = g_params.ratchet_step;
            int32_t idx = _round(g_motor.target / step);
            float detent = (float)idx * step;
            float err = _constrain(detent - shaft_angle, -APP_RATCHET_MAX_STEP,
                                   APP_RATCHET_MAX_STEP);
            float uq = (g_params.ratchet_stiffness * err)
                     - (g_params.ratchet_damping * shaft_velocity);
            voltage.q = _constrain(uq, -voltage_limit, voltage_limit);
            break;
        }

        case MOTOR_MODE_DISABLED:
        default:
            voltage.q = 0.0f;
            break;
        }
    }

    g_motor.voltage_q = voltage.q;
    g_motor.enabled   = Motor_IsEnabled();

    uint8_t status = 0u;

    if (g_motor.enabled != 0u)   { status |= STATUS_ENABLED; }
    if (g_motor.calibrated != 0u){ status |= STATUS_CALIBRATED; }
    if (g_motor.fault != 0u)     { status |= STATUS_FAULT; }
    if (g_motor.sensor_ok != 0u) { status |= STATUS_SENSOR_OK; }
    if (Calibration_IsActive() != 0u) { status |= STATUS_CALIBRATING; }
    if ((g_motor.status & STATUS_OFFLINE) != 0u) { status |= STATUS_OFFLINE; }
    if (absf_local(shaft_velocity) > 1.0f)       { status |= STATUS_MOVING; }

    g_motor.status = status;
}

void MotorApp_Loop(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_tick_ms;
    if ((elapsed > APP_CONTROL_MAX_GAP_MS) && (Motor_IsEnabled() != 0u))
    {
        MotorApp_LatchStop();
    }

    if (Calibration_IsActive() != 0u)
    {
        (void)MagneticSensor_Update();
    }
    else
    {
        loopFOC();
    }

    now = HAL_GetTick();
    if (now != last_tick_ms)
    {
        elapsed = now - last_tick_ms;
        last_tick_ms = now;
        control_tick(now, elapsed);
    }

    CanProtocol_Process();
    if (CanProtocol_IsResetPending() == 0u)
    {
        poll_uart();
        Calibration_Update(HAL_GetTick());
    }
}

/* ------------------------------------------------------------------------- */
/* Command handling                                                          */
/* ------------------------------------------------------------------------- */
static void select_mode(MotorMode mode)
{
    if (mode == g_motor.mode)
    {
        return;
    }

    vel_integral = 0.0f;
    voltage.q = 0.0f;
    g_motor.mode = mode;
    g_motor.target = ((mode == MOTOR_MODE_POSITION) || (mode == MOTOR_MODE_RATCHET))
                     ? shaft_angle : 0.0f;
}

AppResult MotorApp_ApplyCommand(uint8_t mode, uint8_t flags, float value,
                                uint8_t from_can)
{
    const uint8_t valid_flags = CMD_FLAG_ENABLE | CMD_FLAG_SAVE |
        CMD_FLAG_CLEAR_FAULT | CMD_FLAG_CALIBRATE | CMD_FLAG_ZERO;
    if ((mode > MOTOR_MODE_RATCHET) || !isfinite(value) ||
        ((flags & (uint8_t)~valid_flags) != 0u) ||
        (((flags & CMD_FLAG_SAVE) != 0u) && (mode != MOTOR_MODE_DISABLED)))
    {
        return APP_BAD_ARG;
    }

    if ((flags & CMD_FLAG_CALIBRATE) != 0u)
    {
        if ((flags & CMD_FLAG_CLEAR_FAULT) != 0u && MotorApp_ClearFault() != APP_OK)
        {
            return APP_BUSY;
        }
        return MotorApp_RequestCalibration();
    }

    if (mode == MOTOR_MODE_DISABLED)
    {
        MotorApp_Stop();
    }
    if (((flags & CMD_FLAG_CLEAR_FAULT) != 0u) && MotorApp_ClearFault() != APP_OK)
    {
        return APP_BUSY;
    }
    if (((flags & CMD_FLAG_ZERO) != 0u) && MotorApp_SetZero() != APP_OK)
    {
        return APP_BUSY;
    }
    if ((flags & CMD_FLAG_SAVE) != 0u)
    {
        return MotorApp_SaveParams();
    }
    if (mode == MOTOR_MODE_DISABLED)
    {
        return APP_OK;
    }
    if ((Safety_HasFault() != 0u) || (Calibration_IsActive() != 0u) ||
        (MagneticSensor_IsOk() == 0u) || (g_motor.calibrated == 0u))
    {
        app_error("ERR: motion interlocked, check STATUS and CAL");
        return APP_BUSY;
    }

    select_mode((MotorMode)mode);
    float limit = 1000.0f;
    if (mode == MOTOR_MODE_TORQUE)
    {
        limit = voltage_limit;
    }
    else if (mode == MOTOR_MODE_VELOCITY)
    {
        limit = velocity_limit;
    }
    g_motor.target = _constrain(value, -limit, limit);

    if ((flags & CMD_FLAG_ENABLE) != 0u)
    {
        (void)MotorApp_Enable(1u);
    }
    if (Motor_IsEnabled() != 0u)
    {
        g_cmd_watchdog = (from_can != 0u) ? 1u : 0u;
        g_motor.last_cmd_ms = HAL_GetTick();
        g_motor.status &= (uint8_t)~STATUS_OFFLINE;
    }
    return APP_OK;
}

AppResult MotorApp_SetMode(MotorMode mode, uint8_t persist)
{
    if (mode > MOTOR_MODE_RATCHET)
    {
        return APP_BAD_ARG;
    }
    if (mode == MOTOR_MODE_DISABLED)
    {
        MotorApp_Stop();
    }
    else if ((Safety_HasFault() != 0u) || (Calibration_IsActive() != 0u) ||
             (Motor_IsEnabled() != 0u))
    {
        return APP_BUSY;
    }

    if (persist != 0u)
    {
        DeviceConfig updated = g_config;
        updated.default_mode = (uint8_t)mode;
        if (Flash_SaveDeviceConfig(&updated) != 0)
        {
            return APP_FLASH_FAIL;
        }
        g_config = updated;
    }
    select_mode(mode);
    return APP_OK;
}

AppResult MotorApp_Enable(uint8_t enable)
{
    if (enable == 0u)
    {
        MotorApp_Stop();
        return APP_OK;
    }
    if ((g_motor.mode == MOTOR_MODE_DISABLED) || (g_motor.calibrated == 0u) ||
        (Safety_HasFault() != 0u) || (Calibration_IsActive() != 0u) ||
        (MagneticSensor_IsOk() == 0u))
    {
        return APP_BUSY;
    }

    if (Motor_IsEnabled() == 0u)
    {
        vel_integral = 0.0f;
        voltage.q = 0.0f;
        Motor_SetEnabled(1u);
        g_motor.enabled = 1u;
        g_motor.status |= STATUS_ENABLED;
    }
    return APP_OK;
}

void MotorApp_Stop(void)
{
    Motor_SetEnabled(0u);
    Calibration_Cancel();
    g_cmd_watchdog = 0u;
    g_motor.mode = MOTOR_MODE_DISABLED;
    g_motor.target = 0.0f;
    g_motor.enabled = 0u;
    vel_integral = 0.0f;
    g_motor.voltage_q = 0.0f;
    g_motor.status &= (uint8_t)~(STATUS_ENABLED | STATUS_CALIBRATING | STATUS_OFFLINE);
}

void MotorApp_LatchStop(void)
{
    Safety_SetFault(FAULT_STOP);
}

AppResult MotorApp_ClearFault(void)
{
    if ((Calibration_IsActive() != 0u) || (MagneticSensor_IsOk() == 0u))
    {
        return APP_BUSY;
    }
    if (Safety_HasFault() != 0u)
    {
        MotorApp_Stop();
    }
    Safety_ClearFault();
    g_motor.status &= (uint8_t)~STATUS_OFFLINE;
    return APP_OK;
}

AppResult MotorApp_SetZero(void)
{
    if ((Calibration_IsActive() != 0u) || (Motor_IsEnabled() != 0u) ||
        (MagneticSensor_IsOk() == 0u) || (g_motor.calibrated == 0u))
    {
        return APP_BUSY;
    }

    sensor_offset = (float)sensor_direction * getAngle();
    g_params.sensor_offset = sensor_offset;
    shaft_angle = 0.0f;
    g_motor.shaft_angle = 0.0f;
    velocity_hist_reset(0.0f);
    return APP_OK;
}

AppResult MotorApp_SaveParams(void)
{
    if (Motor_IsEnabled() != 0u || Calibration_IsActive() != 0u)
    {
        return APP_BUSY;
    }
    return (Flash_SaveSettings(&g_params, &g_config) == 0) ? APP_OK : APP_FLASH_FAIL;
}

AppResult MotorApp_LoadDefaults(void)
{
    MotorApp_Stop();
    MotorParams params;
    DeviceConfig config;
    Flash_LoadDefaults(&params, &config);
    if (Flash_SaveSettings(&params, &config) != 0)
    {
        return APP_FLASH_FAIL;
    }

    g_params = params;
    g_config = config;
    pole_pairs = (int)g_params.pole_pairs;
    voltage_limit = g_params.voltage_limit;
    velocity_limit = g_params.velocity_limit;
    voltage_sensor_align = 0.6f * voltage_limit;
    sensor_direction = Direction_CW;
    zero_electric_angle = 0.0f;
    sensor_offset = 0.0f;
    g_motor.calibrated = 0u;
    g_motor.status &= (uint8_t)~STATUS_CALIBRATED;

    CanProtocol_SetNodeId(g_config.node_id);
    Motor_InitFOC();
    velocity_hist_reset(shaft_angle);
    return APP_OK;
}

AppResult MotorApp_SetNodeId(uint8_t id, uint8_t persist)
{
    if ((id < CAN_NODE_ID_MIN) || (id > CAN_NODE_ID_MAX))
    {
        return APP_BAD_ARG;
    }
    if ((Motor_IsEnabled() != 0u) || (Calibration_IsActive() != 0u))
    {
        return APP_BUSY;
    }
    DeviceConfig updated = g_config;
    updated.node_id = id;
    if ((persist != 0u) && (Flash_SaveDeviceConfig(&updated) != 0))
    {
        return APP_FLASH_FAIL;
    }
    CanProtocol_SetNodeId(id);
    g_config = updated;
    return APP_OK;
}

static AppResult update_params(const MotorParams *updated, uint8_t persist)
{
    if (Calibration_IsActive() != 0u)
    {
        return APP_BUSY;
    }
    if (persist != 0u)
    {
        if (Motor_IsEnabled() != 0u)
        {
            return APP_BUSY;
        }
        if (Flash_SaveMotorParams(updated) != 0)
        {
            return APP_FLASH_FAIL;
        }
    }
    g_params = *updated;
    return APP_OK;
}

int MotorApp_SetPolePairs(int32_t poles, uint8_t persist)
{
    if ((poles < 1) || (poles > 64))
    {
        return APP_BAD_ARG;
    }
    if (Calibration_IsActive() != 0u)
    {
        return APP_BUSY;
    }

    MotorApp_Stop();
    MotorParams updated = g_params;
    updated.pole_pairs = poles;
    updated.sensor_direction = Direction_UNKNOWN;
    updated.zero_electric_angle = 0.0f;
    updated.sensor_offset = 0.0f;
    AppResult result = update_params(&updated, persist);
    if (result == APP_OK)
    {
        pole_pairs = (int)poles;
        sensor_direction = Direction_CW;
        zero_electric_angle = 0.0f;
        sensor_offset = 0.0f;
        g_motor.calibrated = 0u;
        g_motor.status &= (uint8_t)~STATUS_CALIBRATED;
    }
    return result;
}

int MotorApp_SetLimits(float max_voltage, float max_velocity, uint8_t persist)
{
    if (!isfinite(max_voltage) || !isfinite(max_velocity) ||
        (max_voltage < 0.5f) || (max_velocity < 1.0f))
    {
        return APP_BAD_ARG;
    }
    float vmax = voltage_power_supply * _1_SQRT3;
    MotorParams updated = g_params;
    updated.voltage_limit = (max_voltage > vmax) ? vmax : max_voltage;
    updated.velocity_limit = (max_velocity > APP_MAX_VELOCITY) ? APP_MAX_VELOCITY : max_velocity;

    AppResult result = update_params(&updated, persist);
    if (result == APP_OK)
    {
        voltage_limit = updated.voltage_limit;
        velocity_limit = updated.velocity_limit;
        voltage_sensor_align = 0.6f * voltage_limit;
        setTargetVoltage(voltage.q);
    }
    return result;
}

int MotorApp_SetGains(float kp, float ki, float pos_kp, uint8_t persist)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(pos_kp) ||
        (kp < 0.0f) || (ki < 0.0f) || (pos_kp < 0.0f) ||
        (kp > 100.0f) || (ki > 1000.0f) || (pos_kp > 100.0f))
    {
        return APP_BAD_ARG;
    }
    MotorParams updated = g_params;
    updated.vel_kp = kp;
    updated.vel_ki = ki;
    updated.pos_kp = pos_kp;
    return update_params(&updated, persist);
}

int MotorApp_SetRatchetParams(float step, float stiffness, float damping,
                              uint8_t persist)
{
    if (!isfinite(step) || !isfinite(stiffness) || !isfinite(damping) ||
        (step < 0.01f) || (step > _PI) ||
        (stiffness < 0.0f) || (stiffness > 100.0f) ||
        (damping < 0.0f) || (damping > 10.0f))
    {
        return APP_BAD_ARG;
    }
    MotorParams updated = g_params;
    updated.ratchet_step = step;
    updated.ratchet_stiffness = stiffness;
    updated.ratchet_damping = damping;
    return update_params(&updated, persist);
}

AppResult MotorApp_RequestCalibration(void)
{
    if (Safety_HasFault() != 0u || MagneticSensor_IsOk() == 0u ||
        Calibration_IsActive() != 0u)
    {
        return APP_BUSY;
    }
    MotorApp_Stop();
    Calibration_Start(HAL_GetTick());
    g_motor.status |= STATUS_CALIBRATING;
    UART_Printf("CAL: running, motor must spin freely\r\n");
    return APP_OK;
}

void MotorApp_Reboot(void)
{
    MotorApp_Stop();
    NVIC_SystemReset();
}

uint8_t MotorApp_IsCalibrated(void)
{
    return g_motor.calibrated;
}

/* ------------------------------------------------------------------------- */
/* UART console                                                              */
/* ------------------------------------------------------------------------- */
#define MAX_TOKENS 5u

static char   *tok[MAX_TOKENS];
static uint8_t ntok;

static int str_ieq(const char *a, const char *b)
{
    while ((*a != '\0') && (*b != '\0'))
    {
        char ca = *a++;
        char cb = *b++;

        if ((ca >= 'a') && (ca <= 'z')) { ca = (char)(ca - 32); }
        if ((cb >= 'a') && (cb <= 'z')) { cb = (char)(cb - 32); }
        if (ca != cb)
        {
            return 0;
        }
    }
    return ((*a == '\0') && (*b == '\0')) ? 1 : 0;
}

static int parse_float(const char *s, float *out)
{
    int    sign   = 1;
    int    digits = 0;
    float  value  = 0.0f;

    if (s == NULL)
    {
        return -1;
    }

    if (*s == '-')      { sign = -1; s++; }
    else if (*s == '+') { s++; }

    while ((*s >= '0') && (*s <= '9'))
    {
        value = (value * 10.0f) + (float)(*s - '0');
        s++;
        digits++;
    }

    if (*s == '.')
    {
        float scale = 0.1f;
        s++;
        while ((*s >= '0') && (*s <= '9'))
        {
            value += (float)(*s - '0') * scale;
            scale *= 0.1f;
            s++;
            digits++;
        }
    }

    if (digits == 0)
    {
        return -1;
    }

    if ((*s == 'e') || (*s == 'E'))
    {
        int exp_sign = 1;
        int exp      = 0;
        int exp_dig  = 0;

        s++;
        if (*s == '-')      { exp_sign = -1; s++; }
        else if (*s == '+') { s++; }

        while ((*s >= '0') && (*s <= '9'))
        {
            if (exp < 100) { exp = (exp * 10) + (*s - '0'); }
            s++;
            exp_dig++;
        }
        if ((exp_dig == 0) || (exp > 100))
        {
            return -1;
        }

        for (int i = 0; i < exp; i++)
        {
            value = (exp_sign > 0) ? (value * 10.0f) : (value * 0.1f);
        }
    }

    if (*s != '\0')
    {
        return -1;
    }

    if (!isfinite(value))
    {
        return -1;
    }
    *out = (sign < 0) ? -value : value;
    return 0;
}

static int parse_int(const char *s, int32_t *out)
{
    if (s == NULL)
    {
        return -1;
    }

    int negative = (*s == '-');
    if (negative || (*s == '+'))
    {
        s++;
    }
    if ((*s < '0') || (*s > '9'))
    {
        return -1;
    }

    uint32_t limit = (uint32_t)INT32_MAX + (negative ? 1u : 0u);
    uint32_t value = 0u;
    while ((*s >= '0') && (*s <= '9'))
    {
        uint32_t digit = (uint32_t)(*s - '0');
        if (value > (limit - digit) / 10u)
        {
            return -1;
        }
        value = value * 10u + digit;
        s++;
    }
    if (*s != '\0')
    {
        return -1;
    }

    if (negative && (value == ((uint32_t)INT32_MAX + 1u)))
    {
        *out = INT32_MIN;
    }
    else
    {
        *out = negative ? -(int32_t)value : (int32_t)value;
    }
    return 0;
}

static int parse_mode(const char *s, MotorMode *mode)
{
    int32_t n;

    if (parse_int(s, &n) == 0)
    {
        if ((n >= 0) && (n <= (int32_t)MOTOR_MODE_RATCHET))
        {
            *mode = (MotorMode)n;
            return 0;
        }
        return -1;
    }

    if (str_ieq(s, "OFF") || str_ieq(s, "DISABLED"))
    {
        *mode = MOTOR_MODE_DISABLED;
        return 0;
    }
    if (str_ieq(s, "TORQUE") || str_ieq(s, "T"))
    {
        *mode = MOTOR_MODE_TORQUE;
        return 0;
    }
    if (str_ieq(s, "VELOCITY") || str_ieq(s, "VEL") || str_ieq(s, "V"))
    {
        *mode = MOTOR_MODE_VELOCITY;
        return 0;
    }
    if (str_ieq(s, "POSITION") || str_ieq(s, "POS") || str_ieq(s, "P"))
    {
        *mode = MOTOR_MODE_POSITION;
        return 0;
    }
    if (str_ieq(s, "RATCHET") || str_ieq(s, "R"))
    {
        *mode = MOTOR_MODE_RATCHET;
        return 0;
    }
    return -1;
}

static void tokenize(char *s)
{
    ntok = 0u;

    while (*s != '\0')
    {
        while ((*s == ' ') || (*s == '\t'))
        {
            *s++ = '\0';
        }
        if (*s == '\0')
        {
            break;
        }
        if (ntok < MAX_TOKENS)
        {
            tok[ntok++] = s;
        }
        while ((*s != '\0') && (*s != ' ') && (*s != '\t'))
        {
            s++;
        }
    }
}

static void print_help(void)
{
    UART_Printf("Commands (case insensitive):\r\n");
    UART_Printf(" HELP INFO STATUS MODE <0-4> EN <0|1>\r\n");
    UART_Printf(" T <V> | V <rad/s> | P <rad> | R <rad>\r\n");
    UART_Printf(" STOP CAL ZERO CLR SAVE DEFAULTS REBOOT\r\n");
    UART_Printf(" ID <1-127> [SAVE] | POLE <n> [SAVE]\r\n");
    UART_Printf(" LIMIT <V> <rad/s> [SAVE]\r\n");
    UART_Printf(" GAIN <kp> <ki> <poskp> [SAVE]\r\n");
    UART_Printf(" RATCHET <step_deg> <stiff> <damp> [SAVE]\r\n");
    UART_Printf("Modes: 0=off 1=torque 2=velocity 3=position 4=ratchet\r\n");
}

static void print_info(void)
{
    MotorParams  p;
    DeviceConfig c;

    int params_ok = (Flash_ReadMotorParams(&p) == 0) ? 1 : 0;
    int config_ok = (Flash_ReadDeviceConfig(&c) == 0) ? 1 : 0;

    UART_Printf("FW %s  node=%d  poles=%d  cal=%d\r\n",
                APP_FW_VERSION_STRING,
                (int)CanProtocol_GetNodeId(),
                pole_pairs,
                (int)g_motor.calibrated);
    UART_Printf("limits U=%.2fV V=%.1frad/s\r\n",
                (double)voltage_limit, (double)velocity_limit);
    UART_Printf("gains kp=%.2f ki=%.1f pos=%.1f\r\n",
                (double)g_params.vel_kp, (double)g_params.vel_ki,
                (double)g_params.pos_kp);
    UART_Printf("ratchet step=%.1fdeg k=%.2f d=%.2f\r\n",
                (double)(g_params.ratchet_step * 57.29578f),
                (double)g_params.ratchet_stiffness,
                (double)g_params.ratchet_damping);
    UART_Printf("flash params=%d config=%d\r\n", params_ok, config_ok);
}

static void print_status(void)
{
    UART_Printf("mode=%d en=%d fault=0x%02x st=0x%02x\r\n",
                (int)g_motor.mode,
                (int)g_motor.enabled,
                (unsigned int)g_motor.fault,
                (unsigned int)g_motor.status);
    UART_Printf("ang=%.3f vel=%.3f tgt=%.3f uq=%.3f\r\n",
                (double)g_motor.shaft_angle,
                (double)g_motor.shaft_velocity,
                (double)g_motor.target,
                (double)g_motor.voltage_q);
    UART_Printf("sensor=%d node=%d\r\n",
                (int)g_motor.sensor_ok,
                (int)CanProtocol_GetNodeId());
}

static void print_result(int result, const char *success, const char *bad_arg)
{
    switch (result)
    {
    case APP_OK:         UART_Printf("%s\r\n", success); break;
    case APP_BUSY:       UART_Printf("ERR: disable output or clear faults first; check STATUS\r\n"); break;
    case APP_FLASH_FAIL: UART_Printf("ERR: flash write failed\r\n"); break;
    default:             UART_Printf("%s\r\n", bad_arg); break;
    }
}

static void process_line(char *line)
{
    int32_t n;
    float   f1;
    float   f2;
    float   f3;

    tokenize(line);
    if (ntok == 0u)
    {
        return;
    }

    char *cmd = tok[0];

    if (str_ieq(cmd, "HELP") || str_ieq(cmd, "?"))
    {
        print_help();
    }
    else if (str_ieq(cmd, "INFO"))
    {
        print_info();
    }
    else if (str_ieq(cmd, "STATUS"))
    {
        print_status();
    }
    else if (str_ieq(cmd, "MODE") || str_ieq(cmd, "MODE?"))
    {
        if ((ntok < 2u) || str_ieq(cmd, "MODE?"))
        {
            UART_Printf("mode=%d\r\n", (int)g_motor.mode);
        }
        else
        {
            MotorMode m;
            if (parse_mode(tok[1], &m) == 0)
            {
                print_result(MotorApp_SetMode(m, 0u), "OK: mode selected", "ERR: bad mode");
            }
            else
            {
                UART_Printf("ERR: bad mode\r\n");
            }
        }
    }
    else if (str_ieq(cmd, "EN"))
    {
        if ((ntok >= 2u) && (parse_int(tok[1], &n) == 0) && ((n == 0) || (n == 1)))
        {
            print_result(MotorApp_Enable((uint8_t)n), "OK", "ERR: EN <0|1>");
        }
        else
        {
            UART_Printf("EN=%d\r\n", (int)g_motor.enabled);
        }
    }
    else if (str_ieq(cmd, "T"))
    {
        if ((ntok >= 2u) && (parse_float(tok[1], &f1) == 0))
        {
            MotorApp_ApplyCommand((uint8_t)MOTOR_MODE_TORQUE,
                                  CMD_FLAG_ENABLE, f1, 0u);
        }
        else
        {
            UART_Printf("ERR: T <volts>\r\n");
        }
    }
    else if (str_ieq(cmd, "V"))
    {
        if ((ntok >= 2u) && (parse_float(tok[1], &f1) == 0))
        {
            MotorApp_ApplyCommand((uint8_t)MOTOR_MODE_VELOCITY,
                                  CMD_FLAG_ENABLE, f1, 0u);
        }
        else
        {
            UART_Printf("ERR: V <rad/s>\r\n");
        }
    }
    else if (str_ieq(cmd, "P"))
    {
        if ((ntok >= 2u) && (parse_float(tok[1], &f1) == 0))
        {
            MotorApp_ApplyCommand((uint8_t)MOTOR_MODE_POSITION,
                                  CMD_FLAG_ENABLE, f1, 0u);
        }
        else
        {
            UART_Printf("ERR: P <rad>\r\n");
        }
    }
    else if (str_ieq(cmd, "R"))
    {
        if ((ntok >= 2u) && (parse_float(tok[1], &f1) == 0))
        {
            MotorApp_ApplyCommand((uint8_t)MOTOR_MODE_RATCHET,
                                  CMD_FLAG_ENABLE, f1, 0u);
        }
        else
        {
            UART_Printf("ERR: R <rad>\r\n");
        }
    }
    else if (str_ieq(cmd, "STOP"))
    {
        MotorApp_LatchStop();
        UART_Printf("OK: stopped, CLR to release\r\n");
    }
    else if (str_ieq(cmd, "CAL"))
    {
        if (MotorApp_RequestCalibration() != APP_OK)
        {
            UART_Printf("ERR: calibration unavailable, check STATUS\r\n");
        }
    }
    else if (str_ieq(cmd, "ZERO"))
    {
        print_result(MotorApp_SetZero(), "OK: angle zeroed", "ERR: zero failed");
    }
    else if (str_ieq(cmd, "CLR") || str_ieq(cmd, "CLEAR"))
    {
        print_result(MotorApp_ClearFault(), "OK: faults cleared", "ERR: clear failed");
    }
    else if (str_ieq(cmd, "SAVE"))
    {
        print_result(MotorApp_SaveParams(), "OK: saved", "ERR: save failed");
    }
    else if (str_ieq(cmd, "DEFAULTS"))
    {
        print_result(MotorApp_LoadDefaults(), "OK: defaults restored, recalibrate", "ERR: defaults failed");
    }
    else if (str_ieq(cmd, "ID") || str_ieq(cmd, "ID?"))
    {
        if ((ntok < 2u) || str_ieq(cmd, "ID?"))
        {
            UART_Printf("ID=%d\r\n", (int)CanProtocol_GetNodeId());
        }
        else if (parse_int(tok[1], &n) == 0)
        {
            uint8_t save = ((ntok >= 3u) && str_ieq(tok[2], "SAVE")) ? 1u : 0u;
            if ((n >= CAN_NODE_ID_MIN) && (n <= CAN_NODE_ID_MAX))
            {
                print_result(MotorApp_SetNodeId((uint8_t)n, save), "OK: node ID set", "ERR: id 1..127");
            }
            else
            {
                UART_Printf("ERR: id 1..127\r\n");
            }
        }
        else
        {
            UART_Printf("ERR: ID <1..127> [SAVE]\r\n");
        }
    }
    else if (str_ieq(cmd, "POLE"))
    {
        if ((ntok >= 2u) && (parse_int(tok[1], &n) == 0))
        {
            uint8_t save = ((ntok >= 3u) && str_ieq(tok[2], "SAVE")) ? 1u : 0u;
            int result = MotorApp_SetPolePairs(n, save);
            if (result == APP_OK)
            {
                UART_Printf("OK: poles=%d, recalibrate\r\n", (int)n);
            }
            else
            {
                print_result(result, "", "ERR: poles 1..64");
            }
        }
        else
        {
            UART_Printf("ERR: POLE <n> [SAVE]\r\n");
        }
    }
    else if (str_ieq(cmd, "LIMIT"))
    {
        if ((ntok >= 3u) && (parse_float(tok[1], &f1) == 0) &&
            (parse_float(tok[2], &f2) == 0))
        {
            uint8_t save = ((ntok >= 4u) && str_ieq(tok[3], "SAVE")) ? 1u : 0u;
            int result = MotorApp_SetLimits(f1, f2, save);
            if (result == APP_OK)
            {
                UART_Printf("OK: limit U=%.2f V=%.1f\r\n",
                            (double)voltage_limit, (double)velocity_limit);
            }
            else
            {
                print_result(result, "", "ERR: LIMIT <V> <rad/s>");
            }
        }
        else
        {
            UART_Printf("ERR: LIMIT <V> <rad/s> [SAVE]\r\n");
        }
    }
    else if (str_ieq(cmd, "GAIN"))
    {
        if ((ntok >= 4u) && (parse_float(tok[1], &f1) == 0) &&
            (parse_float(tok[2], &f2) == 0) &&
            (parse_float(tok[3], &f3) == 0))
        {
            uint8_t save = ((ntok >= 5u) && str_ieq(tok[4], "SAVE")) ? 1u : 0u;
            int result = MotorApp_SetGains(f1, f2, f3, save);
            if (result == APP_OK)
            {
                UART_Printf("OK: gains set\r\n");
            }
            else
            {
                print_result(result, "", "ERR: bad gains");
            }
        }
        else
        {
            UART_Printf("ERR: GAIN <kp> <ki> <poskp> [SAVE]\r\n");
        }
    }
    else if (str_ieq(cmd, "RATCHET"))
    {
        if ((ntok >= 4u) && (parse_float(tok[1], &f1) == 0) &&
            (parse_float(tok[2], &f2) == 0) &&
            (parse_float(tok[3], &f3) == 0))
        {
            uint8_t save = ((ntok >= 5u) && str_ieq(tok[4], "SAVE")) ? 1u : 0u;
            float step_rad = f1 * (_PI / 180.0f);

            int result = MotorApp_SetRatchetParams(step_rad, f2, f3, save);
            if (result == APP_OK)
            {
                UART_Printf("OK: ratchet step=%.1fdeg\r\n", (double)f1);
            }
            else
            {
                print_result(result, "", "ERR: bad ratchet parameters");
            }
        }
        else
        {
            UART_Printf("ERR: RATCHET <deg> <stiff> <damp> [SAVE]\r\n");
        }
    }
    else if (str_ieq(cmd, "REBOOT"))
    {
        MotorApp_Stop();
        UART_Printf("OK: rebooting\r\n");
        HAL_Delay(20u);
        NVIC_SystemReset();
    }
    else
    {
        UART_Printf("ERR: unknown '%s', try HELP\r\n", cmd);
    }

}

static void poll_uart(void)
{
    for (uint8_t budget = 0u; budget < 64u; budget++)
    {
        uint8_t c;
        int received = UART_ReadByte(&c);
        if (received == 0)
        {
            break;
        }
        if (received < 0)
        {
            line_discard = 1u;
            continue;
        }

        if ((c == '\r') || (c == '\n'))
        {
            if ((line_discard == 0u) && (line_len > 0u))
            {
                line_buf[line_len] = '\0';
                process_line(line_buf);
            }
            line_len = 0u;
            line_discard = 0u;
        }
        else if (line_discard == 0u)
        {
            if ((c == 0x08u) || (c == 0x7Fu))
            {
                if (line_len > 0u)
                {
                    line_len--;
                }
            }
            else if ((c >= 0x20u) && (c < 0x7Fu))
            {
                if (line_len < (UART_LINE_SIZE - 1u))
                {
                    line_buf[line_len++] = (char)c;
                }
                else
                {
                    line_discard = 1u;
                }
            }
        }
    }
}
