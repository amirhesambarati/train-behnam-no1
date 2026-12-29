#ifndef STM32_PRINTF_UART_H
#define STM32_PRINTF_UART_H

#include "main.h"
#include "stdio.h"
#include "string.h"

#ifdef __cplusplus
extern "C" {
#endif

void Log(const char* log);
void UART_TX_Task(void);

#ifdef __cplusplus
}
#endif

#endif
