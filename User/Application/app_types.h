/**
  ******************************************************************************
  * @file    app_types.h
  * @brief   Types shared between the application and communication layers.
  ******************************************************************************
  */
#ifndef __APP_TYPES_H
#define __APP_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** Operating modes.  The numeric value is part of the CAN/UART protocol, so
 *  never renumber an existing entry. */
typedef enum
{
    MOTOR_MODE_DISABLED       = 0,
    MOTOR_MODE_TORQUE         = 1,   /* open-loop voltage / torque           */
    MOTOR_MODE_VELOCITY       = 2,   /* closed-loop speed                    */
    MOTOR_MODE_POSITION       = 3,   /* 位同步: position + speed cascade     */
    MOTOR_MODE_RATCHET        = 4,   /* 棘轮: haptic detent / ratchet        */
    MOTOR_MODE_VELOCITY_OPEN  = 5,   /* open-loop speed (no sensor needed)   */
    MOTOR_MODE_POSITION_OPEN  = 6    /* open-loop angle (no sensor needed)   */
} MotorMode;

/** Status bits reported in the CAN feedback frame and UART "STATUS". */
#define STATUS_ENABLED      0x01u
#define STATUS_CALIBRATED   0x02u
#define STATUS_FAULT        0x04u
#define STATUS_OFFLINE      0x08u
#define STATUS_MOVING       0x10u
#define STATUS_SENSOR_OK    0x20u
#define STATUS_CALIBRATING  0x40u

/** Fault bits (sticky until a clear-fault command). */
#define FAULT_NONE          0x00u
#define FAULT_SENSOR        0x01u
#define FAULT_DRIVER        0x02u
#define FAULT_OVERCURRENT   0x04u
#define FAULT_STALL         0x08u
#define FAULT_OFFLINE       0x10u
#define FAULT_CALIBRATION   0x20u
#define FAULT_OVERVOLTAGE   0x40u
#define FAULT_STOP          0x80u

typedef enum
{
    APP_OK = 0,
    APP_BAD_ARG = -1,
    APP_BUSY = -2,
    APP_FLASH_FAIL = -3
} AppResult;

/** Command flags shared by the CAN and UART front ends. */
#define CMD_FLAG_ENABLE       0x01u
#define CMD_FLAG_SAVE         0x02u
#define CMD_FLAG_CLEAR_FAULT  0x04u
#define CMD_FLAG_CALIBRATE    0x08u
#define CMD_FLAG_ZERO         0x10u

/** Snapshot of the motor state, used by the communication layers. */
typedef struct
{
    float     shaft_angle;       /* [rad]                                 */
    float     shaft_velocity;    /* [rad/s]                               */
    float     target;            /* mode dependent set-point              */
    float     voltage_q;         /* [V]                                   */
    MotorMode mode;
    uint8_t   enabled;
    uint8_t   calibrated;
    uint8_t   sensor_ok;
    uint8_t   fault;
    uint8_t   status;
    uint32_t  last_cmd_ms;
    uint32_t  last_sensor_ms;
} MotorState;

#ifdef __cplusplus
}
#endif

#endif /* __APP_TYPES_H */
