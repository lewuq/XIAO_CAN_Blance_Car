#ifndef SOFTWARE_I2C_H
#define SOFTWARE_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void I2C_Soft_Init(void);

/* Read consecutive registers. Returns -1 on NACK or a bus line error. */
int I2C_Soft_Read(uint8_t address, uint8_t reg, uint8_t *data, uint8_t length);

#ifdef __cplusplus
}
#endif

#endif
