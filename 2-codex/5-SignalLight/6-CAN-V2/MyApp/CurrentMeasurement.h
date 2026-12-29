#ifndef CURRENT_MEASUREMENT_H
#define CURRENT_MEASUREMENT_H
#include "BoardConfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Start circular ADC DMA after ADC and DMA initialization. */
HAL_StatusTypeDef CurrentMeasurement_Init(ADC_HandleTypeDef *adc);
/* Main loop only. Returns 1 for a new scan; consumes the accumulated
 * over-threshold mask (bit 0 = channel 1). Both buffers must be valid. */
uint8_t CurrentMeasurement_Take(uint16_t raw[SENSE_COUNT], uint32_t *over_mask);
/* Startup only; all sensors must have zero current. Only all_on=0 is supported. */
HAL_StatusTypeDef CurrentMeasurement_CalibrateZeroForState(ADC_HandleTypeDef *adc,
                                                           uint8_t all_on);
HAL_StatusTypeDef CurrentMeasurement_CalibrateZero(ADC_HandleTypeDef *adc);
/* Subtract the OFF baseline from a raw sample. index is zero-based. */
uint16_t CurrentMeasurement_Compensate(uint8_t index, uint16_t raw);

#ifdef __cplusplus
}
#endif

#endif
