#ifndef DIGITAL_INPUTS_H
#define DIGITAL_INPUTS_H

#include <stdint.h>

#define DIGITAL_INPUT_COUNT 14U

/* channel: 1..14. Returns 0 (LOW), 1 (HIGH), or -1 (invalid channel). */
int8_t DI_Read(uint8_t channel);

/* Bit 0 = input 1, ..., bit 13 = input 14. Reads pins sequentially. */
uint16_t DI_ReadAll(void);

#endif
