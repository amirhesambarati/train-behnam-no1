/**
 * @file    uart.h
 * @brief   Temporary debug UART logger for CAN traffic and ADC samples.
 *
 * - Logs every CAN1/CAN2 RX and TX frame as a text line.
 * - Every 5 seconds logs the 12 ADC samples.
 * - Fully non-blocking: uses a ring buffer + HAL_UART_Transmit_IT.
 */
#ifndef UART_H
#define UART_H

#include "main.h"
#include "can.h"
#include <stdint.h>

#define UART_LOG_PERIOD_MS   5000U

void uart_init(void);

/* Call continuously from main loop. Never blocks. */
void uart_task(void);

/* Signature matches can_event_cb_t. */
void uart_send_can_event(can_bus_t bus,
                         can_dir_t dir,
                         uint32_t id,
                         const uint8_t *data,
                         uint8_t len);

/* Optional: write a raw zero-terminated string to the debug UART. */
void uart_write_string(const char *str);

#endif /* UART_H */
