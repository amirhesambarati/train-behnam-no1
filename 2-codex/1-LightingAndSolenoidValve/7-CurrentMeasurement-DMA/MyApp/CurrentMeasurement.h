#ifndef CURRENT_MEASUREMENT_H
#define CURRENT_MEASUREMENT_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the circular DMA of all 12 inputs. Call once after MX_ADC1_Init().
 * CubeMX: scan mode, continuous conversion, 12 ranks (IN10..IN13, IN0..IN7),
 * 144-cycle sampling time, DMA circular, DMA continuous requests enabled.
 * This file provides HAL_ADC_ConvCpltCallback and
 * HAL_ADC_ConvHalfCpltCallback, so do not define them in main.c.
 */
HAL_StatusTypeDef CurrentMeasurement_Init(ADC_HandleTypeDef *adc);

/* Call from the main loop. Every 10 ms stores one complete scan (all 12
 * inputs updated) in the filter history used by the read functions.
 */
void CurrentMeasurement_Task(void);

/* input: 1..12; raw result: 0..4095 from the newest complete scan. */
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
 * Blocks while calibrating and requires CurrentMeasurement_Init() first.
 */
HAL_StatusTypeDef CurrentMeasurement_CalibrateZeroForState(
    ADC_HandleTypeDef *adc, uint8_t all_on);

/* Selects a profile without switching outputs: 0 = OFF, nonzero = ON. */
void CurrentMeasurement_SetAllOnCompensation(uint8_t enabled);

/* Uses the selected zero profile and the median of the newest 10 ms scans
 * (up to five, i.e. a 50 ms window). */
HAL_StatusTypeDef CurrentMeasurement_ReadCC6900(
    ADC_HandleTypeDef *adc, uint8_t input, float vref, float *amps);

#ifdef __cplusplus
}
#endif

#endif /* CURRENT_MEASUREMENT_H */
