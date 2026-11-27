/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   Compile-time configuration of the CAN BLDC driver.
  *
  * All tunable defaults live here.  Values marked "runtime" can also be
  * changed over UART or CAN and are stored in flash (see FlashStorage).
  ******************************************************************************
  */
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"

/* -------------------------------------------------------------------------
 * Firmware identification
 * ---------------------------------------------------------------------- */
#define APP_FW_VERSION_MAJOR        1
#define APP_FW_VERSION_MINOR        1
#define APP_FW_VERSION_STRING       "1.1.0"

/* -------------------------------------------------------------------------
 * Motor / power stage defaults (runtime, stored in flash)
 * ---------------------------------------------------------------------- */
#define MOTOR_POLE_PAIRS_DEFAULT    7
#define MOTOR_VOLTAGE_SUPPLY        12.0f   /* DC bus voltage [V]            */
#define MOTOR_VOLTAGE_LIMIT         6.9f    /* max |Uq| [V]                  */
#define MOTOR_VELOCITY_LIMIT        200.0f  /* max shaft speed [rad/s]       */
#define MOTOR_CURRENT_LIMIT         2.0f    /* informational [A]             */

/* -------------------------------------------------------------------------
 * Control loop timing
 * ---------------------------------------------------------------------- */
#define APP_CONTROL_HZ              1000u
#define APP_CONTROL_DT              (1.0f / (float)APP_CONTROL_HZ)
#define APP_CONTROL_MAX_GAP_MS      20u

/* First order low-pass used by the speed estimator (0..1, smaller = slower) */
#define APP_VEL_LPF_ALPHA           0.25f

/* Velocity PI (inner loop), output in volt */
#define APP_VEL_KP_DEFAULT          0.30f
#define APP_VEL_KI_DEFAULT          12.0f

/* Position P (outer loop), output in rad/s */
#define APP_POS_KP_DEFAULT          8.0f

/* -------------------------------------------------------------------------
 * Ratchet / haptic detent mode
 * ---------------------------------------------------------------------- */
#define APP_RATCHET_STEP_DEFAULT    0.26179939f  /* 15 deg [rad]             */
#define APP_RATCHET_STIFFNESS       4.0f         /* [V/rad]                  */
#define APP_RATCHET_DAMPING         0.04f        /* [V/(rad/s)]              */
#define APP_RATCHET_MAX_STEP        1.57079633f  /* 90 deg [rad]             */

/* -------------------------------------------------------------------------
 * Safety supervision
 * ---------------------------------------------------------------------- */
#define APP_CMD_TIMEOUT_MS          500u    /* host command watchdog         */
#define APP_SENSOR_TIMEOUT_MS       50u     /* AS5600 response watchdog      */
#define APP_STALL_TIMEOUT_MS        800u    /* velocity mode stall detection */
#define APP_STALL_VELOCITY          5.0f    /* [rad/s]                       */
#define APP_STALL_VOLTAGE           1.5f    /* [V]                           */
#define APP_MAX_ANGLE_JUMP          1.5f    /* [rad] per 1 ms sample         */
#define APP_MAX_VELOCITY            400.0f  /* hard clamp [rad/s]            */

/* -------------------------------------------------------------------------
 * CAN protocol
 * ---------------------------------------------------------------------- */
#define CAN_NODE_ID_MIN             1
#define CAN_NODE_ID_MAX             127
#define CAN_NODE_ID_DEFAULT         1
#define CAN_BAUDRATE                1000000u

/*
 * Standard (11-bit) identifier map.  All identifiers are 11-bit.
 *
 *   0x000                    broadcast "stop all"
 *   0x100, 0x200             legacy torque broadcast  (node 1..4 / 5..8)
 *   0x300 + id               command frame           (node 1..127)
 *   0x400 + id               feedback frame          (node 1..127)
 *   0x500 + id               configuration frame     (node 1..127)
 */
#define CAN_ID_BROADCAST            0x000u
#define CAN_ID_LEGACY_LOW           0x100u
#define CAN_ID_LEGACY_HIGH          0x200u
#define CAN_ID_CMD_BASE             0x300u
#define CAN_ID_FEEDBACK_BASE        0x400u
#define CAN_ID_CONFIG_BASE          0x500u

#define CAN_PROTO_LEGACY_ENABLE     1
#define CAN_PROTO_CHECKSUM_ENABLE   1
#define CAN_PROTO_LEGACY_MAX_ID     8
#define CAN_FEEDBACK_PERIOD_MS      10u
#define CAN_LEGACY_FEEDBACK_PERIOD_MS 2u

/* -------------------------------------------------------------------------
 * UART console
 * ---------------------------------------------------------------------- */
#define UART_BAUDRATE               115200u
#define UART_RX_RING_SIZE           256u
#define UART_LINE_SIZE              96u

/* -------------------------------------------------------------------------
 * Flash parameter storage (last two 1 KB pages of the 32 KB part)
 * ---------------------------------------------------------------------- */
#define FLASH_PARAM_ADDR            0x08007800u   /* page 30 */
#define FLASH_CONFIG_ADDR           0x08007C00u   /* page 31 */
#define FLASH_STORAGE_MAGIC         0xA5A5A5A5u

/* -------------------------------------------------------------------------
 * Board pins
 * ---------------------------------------------------------------------- */
#define APP_LED_PORT                GPIOC
#define APP_LED_PIN                 GPIO_PIN_13
#define APP_KEY_PORT                GPIOA
#define APP_KEY_PIN                 GPIO_PIN_3
#define APP_DRV_EN_PORT             GPIOA
#define APP_DRV_EN_PIN              GPIO_PIN_4

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H */
