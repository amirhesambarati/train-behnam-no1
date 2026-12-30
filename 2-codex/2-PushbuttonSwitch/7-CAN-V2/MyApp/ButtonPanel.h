#ifndef BUTTON_PANEL_H
#define BUTTON_PANEL_H
#include "PanelConfig.h"
void Panel_Init(ADC_HandleTypeDef *adc, CAN_HandleTypeDef *can1,CAN_HandleTypeDef *can2);
void Panel_Task(void);
#endif
