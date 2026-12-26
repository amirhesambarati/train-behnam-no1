#ifndef BOARD_LIB_DIGITAL_OUT_H
#define BOARD_LIB_DIGITAL_OUT_H

#include <stdint.h>
#define DIGITAL_OUT_COUNT 12u
#define DIGITAL_OUT_MASK 0x0FFFu
void DigitalOut_Init(void);
void DigitalOut_Command(uint16_t bits);
void DigitalOut_Latch(uint16_t faults);
void DigitalOut_Permit(uint8_t permit);
uint16_t DigitalOut_State(void);
uint16_t DigitalOut_Faults(void);
/* Capture outputs eligible for the next sample; consume only unchanged ones. */
void DigitalOut_SampleBegin(void);
uint16_t DigitalOut_SampleEligible(void);

#endif
