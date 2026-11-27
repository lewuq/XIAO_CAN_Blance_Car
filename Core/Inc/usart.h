/**
  ******************************************************************************
  * @file    usart.h
  * @brief   USART1 command console (PA9 = TX, PA10 = RX, 115200 8N1).
  *
  * Reception is interrupt driven into a lock-free ring buffer; the
  * application drains it from the main loop.
  ******************************************************************************
  */
#ifndef __USART_H
#define __USART_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"

extern UART_HandleTypeDef huart1;

void MX_USART1_UART_Init(void);

/** @brief (Re-)arm the single-byte interrupt reception. */
void UART_StartRx(void);

/** @brief Pop one received byte. @return 1 for a byte, 0 if empty, -1 after receive data loss. */
int UART_ReadByte(uint8_t *out);

/** @brief Queue bytes for interrupt-driven transmission. */
void UART_Write(const uint8_t *data, uint16_t len);

/** @brief Transmit a NUL terminated string. */
void UART_WriteString(const char *s);

/** @brief printf-like helper (float support depends on the library). */
void UART_Printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H */
