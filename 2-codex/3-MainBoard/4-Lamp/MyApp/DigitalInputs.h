#ifndef DIGITAL_INPUTS_H
#define DIGITAL_INPUTS_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef enum {
    DIN_SWITCH_ON = 0,
    DIN_SWITCH_START,
    DIN_DIRECTION_R,
    DIN_DIRECTION_N,
    DIN_DIRECTION_D,
    DIN_COUNT
} DIN_Input;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_level;
} DIN_PinConfig;

typedef struct {
    uint8_t state[DIN_COUNT]; /* 0 = inactive, 1 = active */
    uint8_t valid_mask;       /* bit DIN_Input: confirmed at least once */
} DIN_Snapshot;

/* Main context only. Other modules may read, but must not modify. */
extern DIN_Snapshot DIN_Stable;

/* Call after MX_GPIO_Init(); uses the board defaults in DigitalInputs.c. */
HAL_StatusTypeDef DIN_InitDefault(void);

/* Call after MX_GPIO_Init(); copies DIN_COUNT entries in enum order. */
HAL_StatusTypeDef DIN_Init(const DIN_PinConfig pins[DIN_COUNT]);
/* Call often in the main loop. Takes at most one sample per tick. */
void DIN_Task(void);

#endif
