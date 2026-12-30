#ifndef STM32_PRINTF_UART_H
#define STM32_PRINTF_UART_H
#include "main.h"
#include <stdio.h>
void Log(const char *log);
void UART_TX_Task(void);
unsigned UART_TX_Free(void);
#endif
