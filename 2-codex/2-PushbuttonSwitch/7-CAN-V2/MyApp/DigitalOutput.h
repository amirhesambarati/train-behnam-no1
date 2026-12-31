#ifndef DIGITAL_OUTPUT_H
#define DIGITAL_OUTPUT_H
#include "PanelConfig.h"
void DO_Init(void);
void DO_Command(uint32_t commands);
void DO_Task(uint8_t permit);
void DO_TripISR(uint16_t high);
uint16_t DO_Latched(void);
uint16_t DO_Actual(void);
#endif
