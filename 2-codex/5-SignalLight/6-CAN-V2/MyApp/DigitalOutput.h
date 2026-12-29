#ifndef DIGITAL_OUTPUT_H
#define DIGITAL_OUTPUT_H
#include "BoardConfig.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { OUT_OFF = 0, OUT_BLINK = 1, OUT_ON = 2 } OutputCommand;
void DigitalOutput_Init(void);
void DigitalOutput_AllOff(void);
/* Outputs 1..18; now is HAL_GetTick() in ms. OUT_OFF clears that latch. */
void DigitalOutput_SetCommand(uint8_t number, OutputCommand command, uint32_t now);
/* Trip active sensed outputs selected by the mask (bit 0 = output 1). */
void DigitalOutput_Trip(uint32_t over_mask);
uint8_t DigitalOutput_IsLatched(uint8_t number);
void DigitalOutput_Task(uint32_t now, uint8_t sensing_ok);

#ifdef __cplusplus
}
#endif

#endif
