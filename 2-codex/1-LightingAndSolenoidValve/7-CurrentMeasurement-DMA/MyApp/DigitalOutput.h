#ifndef DIGITAL_OUTPUT_H
#define DIGITAL_OUTPUT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Valid output numbers: 1 to 12. Others are ignored. */
void DigitalOutput_On(uint8_t number);
void DigitalOutput_Off(uint8_t number);
void DigitalOutput_Toggle(uint8_t number);
void DigitalOutput_AllOff(void);
void DigitalOutput_SetAll(uint16_t mask);
#ifdef __cplusplus
}
#endif

#endif
