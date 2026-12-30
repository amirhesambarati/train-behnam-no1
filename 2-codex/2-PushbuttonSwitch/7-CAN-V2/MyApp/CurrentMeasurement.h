#ifndef CURRENT_MEASUREMENT_H
#define CURRENT_MEASUREMENT_H
#include "PanelConfig.h"
HAL_StatusTypeDef CM_Start(ADC_HandleTypeDef *adc);
uint8_t CM_Healthy(uint32_t now);
void CM_Task(void);
const uint16_t *CM_Raw(void);
const uint16_t *CM_Filtered_uA(void);
void CM_ScanISR(ADC_HandleTypeDef *adc, unsigned half);
void CM_ErrorISR(ADC_HandleTypeDef *adc);
#endif
