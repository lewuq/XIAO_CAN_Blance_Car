#ifndef SAFETY_H
#define SAFETY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void Safety_Init(void);
void Safety_Update(uint32_t now);
void Safety_SetFault(uint8_t fault);
void Safety_ClearFault(void);
uint8_t Safety_HasFault(void);

#ifdef __cplusplus
}
#endif

#endif
