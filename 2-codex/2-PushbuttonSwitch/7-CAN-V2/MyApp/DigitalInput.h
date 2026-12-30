#ifndef DIGITAL_INPUT_H
#define DIGITAL_INPUT_H
#include "PanelConfig.h"
void DI_Sample(void);
uint16_t DI_Pressed(void);
void DI_Build(uint8_t group, uint8_t data[8], uint32_t epochs[7]);
void DI_Confirm(uint8_t group, const uint8_t data[8], const uint32_t epochs[7]);
#endif
