#ifndef BOARD_LIB_UART_H
#define BOARD_LIB_UART_H

#include "stm32f4xx_hal.h"
#ifndef BOARD_UART_DEBUG
#define BOARD_UART_DEBUG 1
#endif
void BoardUart_Init(UART_HandleTypeDef *huart);
void BoardUart_Service(void);
void BoardUart_CanFrame(unsigned bus, uint8_t tx, uint16_t id,
                       uint8_t len, const uint8_t *data, uint32_t tick);
/* Enqueue one line containing DIGITAL_OUT_COUNT ADC readings in rank order. */
void BoardUart_AdcSamples(const uint16_t *values, uint32_t tick);
uint32_t BoardUart_Dropped(void);

#endif
