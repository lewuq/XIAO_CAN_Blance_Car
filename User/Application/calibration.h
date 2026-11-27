/**
  ******************************************************************************
  * @file    calibration.h
  * @brief   Rotor alignment: sensor direction and zero electrical angle.
  ******************************************************************************
  */
#ifndef __CALIBRATION_H
#define __CALIBRATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void Calibration_Start(uint32_t now);
void Calibration_Update(uint32_t now);
void Calibration_Cancel(void);
uint8_t Calibration_IsActive(void);

#ifdef __cplusplus
}
#endif

#endif /* __CALIBRATION_H */
