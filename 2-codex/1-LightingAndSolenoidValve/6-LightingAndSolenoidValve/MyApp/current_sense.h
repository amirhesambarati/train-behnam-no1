/**
 * @file    current_sense.h
 * @brief   12-channel ADC1 DMA current sensing with 100 ms non-blocking check.
 *
 * If any ADC sample is below CURRENT_SENSE_THRESHOLD (2730), the matching
 * digital output is forced LOW and its CAN TX byte is forced to 0 until a
 * CAN byte 0 is received for that channel.
 */
#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define CURRENT_SENSE_COUNT       12U
#define CURRENT_SENSE_THRESHOLD   2730U
#define CURRENT_SENSE_PERIOD_MS   100U

/*
 * ADC1 scan order = CubeMX rank order (ranks 1..12):
 *   CurrentSens1..4  -> PC0..PC3  -> IN10..IN13
 *   CurrentSens5..12 -> PA0..PA7  -> IN0..IN7
 * Keep this in sync with the ADC1 rank order in CubeMX.
 */
#define CURRENT_SENSE_ADC_CHANNELS \
    { ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13, \
      ADC_CHANNEL_0,  ADC_CHANNEL_1,  ADC_CHANNEL_2,  ADC_CHANNEL_3,  \
      ADC_CHANNEL_4,  ADC_CHANNEL_5,  ADC_CHANNEL_6,  ADC_CHANNEL_7 }

void            current_sense_init(void);

/* Call continuously from main loop. Never blocks. */
void            current_sense_task(void);

const uint16_t *current_sense_get_samples(void);
uint16_t        current_sense_get_sample(uint8_t index);
bool            current_sense_is_short(uint8_t index);

#endif /* CURRENT_SENSE_H */
