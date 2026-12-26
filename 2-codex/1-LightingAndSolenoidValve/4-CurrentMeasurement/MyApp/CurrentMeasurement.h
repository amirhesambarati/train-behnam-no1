#ifndef CURRENT_MEASUREMENT_H
#define CURRENT_MEASUREMENT_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* input: 1..12; raw result: 0..4095. */
HAL_StatusTypeDef CurrentMeasurement_ReadRaw(
    ADC_HandleTypeDef *adc, uint8_t input, uint16_t *raw);

/* zero_v and volts_per_amp are measured at the ADC input. */
HAL_StatusTypeDef CurrentMeasurement_ReadAmps(
    ADC_HandleTypeDef *adc, uint8_t input,
    float vref, float zero_v, float volts_per_amp, float *amps);

/* Calibrates only the all-OFF profile. */
HAL_StatusTypeDef CurrentMeasurement_CalibrateZero(
    ADC_HandleTypeDef *adc);

/* Startup calibration; all currents must be zero.
 * all_on: 0 = all outputs OFF, 1 = all outputs ON.
 * Does not switch outputs or change the selected profile.
 */
HAL_StatusTypeDef CurrentMeasurement_CalibrateZeroForState(
    ADC_HandleTypeDef *adc, uint8_t all_on);

/* Selects a profile without switching outputs: 0 = OFF, nonzero = ON. */
void CurrentMeasurement_SetAllOnCompensation(uint8_t enabled);

/* Uses the selected zero profile and the median of five ADC samples. */
HAL_StatusTypeDef CurrentMeasurement_ReadCC6900(
    ADC_HandleTypeDef *adc, uint8_t input, float vref, float *amps);

#ifdef __cplusplus
}
#endif

#endif /* CURRENT_MEASUREMENT_H */
