#ifndef ANALOG_INPUTS_H
#define ANALOG_INPUTS_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define AIN_PRESSURE_COUNT 8u

typedef enum {
    AIN_BATTERY_VOLTAGE, AIN_JOYSTICK_2_X, AIN_JOYSTICK_2_Y,
    AIN_JOYSTICK_1_X, AIN_JOYSTICK_1_Y, AIN_SPEED, AIN_RPM,
    AIN_GAS_FEEDBACK_2, AIN_GAS_FEEDBACK_1, AIN_FUEL,
    AIN_PRESSURE_MUX, AIN_BATTERY_CURRENT, AIN_COUNT
} AIN_Channel;

typedef struct {
    uint16_t raw[AIN_COUNT];
    uint16_t filtered[AIN_COUNT]; /* AIN_PRESSURE_MUX: filtered value for pressure_index only */
    uint16_t pressure_raw[AIN_PRESSURE_COUNT];
    uint16_t pressure_filtered[AIN_PRESSURE_COUNT];
    uint8_t pressure_index;      /* MUX address of the last completed scan */
    uint8_t pressure_valid_mask; /* bit i: sensor i has a recent sample */
    uint32_t scan_count;
    uint32_t error;               /* HAL ADC error bits or AIN_ERROR_* */
} AIN_Snapshot;

#define AIN_ERROR_START  (1UL << 31)
#define AIN_ERROR_TIMING (1UL << 30)

/* Call once after GPIO/DMA/ADC1 init; no timer or ADC/DMA IRQ is used. */
HAL_StatusTypeDef AIN_Start(ADC_HandleTypeDef *adc);
/* Call frequently from the main loop; never waits for a conversion. */
void AIN_Task(void);
/* Main loop only. Copies the latest snapshot, not necessarily a new scan.
 * False: NULL output, startup, stale scan or fault. For non-NULL output,
 * error remains available for diagnostics even on false.
 * On true, check pressure_valid_mask separately for each pressure sensor. */
bool AIN_Read(AIN_Snapshot *out);

#endif
