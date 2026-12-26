#ifndef BOARD_LIB_CURRENT_SENSE_H
#define BOARD_LIB_CURRENT_SENSE_H

#include "stm32f4xx_hal.h"
#define CURRENT_SENSE_PERIOD_MS 100u
#define CURRENT_SENSE_THRESHOLD 2730u
#define CURRENT_SENSE_DMA_TIMEOUT_MS 5u
void CurrentSense_Init(ADC_HandleTypeDef *hadc);
void CurrentSense_Service(void);
uint8_t CurrentSense_Failed(void); /* sticky subsystem failure, reset required */

#endif
