
#include "main.h"
#include "stdio.h"
#include "string.h"

void Log(const char* log);
void UART_TX_Task(void);
/* Enqueue the whole line or return 0 without writing. */
int UART_LogTryWrite(const char *data, size_t len);