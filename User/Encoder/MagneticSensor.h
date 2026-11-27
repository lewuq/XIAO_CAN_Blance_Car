/**
  ******************************************************************************
  * @file    MagneticSensor.h
  * @brief   AS5600 magnetic encoder driver (bit-banged I2C).
  *
  * The sensor returns a 12-bit raw angle.  This driver tracks the number of
  * turns and exposes a continuous mechanical angle in radians.
  ******************************************************************************
  */
#ifndef __MAGNETIC_SENSOR_H
#define __MAGNETIC_SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define AS5600_I2C_ADDR     0x36u
#define AS5600_RAW_ANGLE    0x0Cu
#define AS5600_CPR          4096

extern long     cpr;
extern float    full_rotation_offset;
extern float    angle_prev;
extern uint8_t  magnetic_sensor_ok;

void  MagneticSensor_Init(void);

/**
  * @brief  Read the sensor once and update the multi-turn angle.
  * @return 0 on success, -1 if the angle or magnetic field is invalid.
  */
int   MagneticSensor_Update(void);

/** @brief Last continuously accumulated mechanical angle [rad]. */
float getAngle(void);

/** @brief Sensor health (1 = latest angle and magnetic field valid). */
uint8_t MagneticSensor_IsOk(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAGNETIC_SENSOR_H */
