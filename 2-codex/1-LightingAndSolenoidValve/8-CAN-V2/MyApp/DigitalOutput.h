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

/* Sets all 12 outputs from a 16-bit mask (bit 0 -> output 1 ...).
 * Also updates the stored ON/OFF command of every channel. */
void DigitalOutput_SetAll(uint16_t mask);

/* Stores the ON/OFF command of one channel coming from the CAN frames.
 * command_on != 0 : request ON (ignored while the channel is latched).
 * command_on == 0 : request OFF and clear the short-circuit latch.
 * The output pin itself is driven by DigitalOutput_Task(). */
void DigitalOutput_SetCommand(uint8_t number, uint8_t command_on);

/* Short-circuit threshold (amps, absolute value) used by the task. */
#define DIGITAL_OUTPUT_SHORT_CIRCUIT_A   4.0f

/* Safety task, call every 10 ms from the main loop.
 * For each channel: ON if commanded and not latched, OFF otherwise;
 * while ON, if |current| >= DIGITAL_OUTPUT_SHORT_CIRCUIT_A the channel
 * is switched OFF and latched until an OFF command is received. */
void DigitalOutput_Task(void);

/* 1 when the output is latched OFF by a short circuit. */
uint8_t DigitalOutput_IsLatched(uint8_t number);

/* Bit mask of all latched channels, bit i = channel i+1. */
uint16_t DigitalOutput_GetLatchedMask(void);

/* Averaged current of one channel in amps (0.0f if out of range). */
float DigitalOutput_GetCurrent(uint8_t number);

#ifdef __cplusplus
}
#endif

#endif
