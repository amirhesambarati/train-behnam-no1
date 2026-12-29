#include "CurrentMonitor.h"
#include "CurrentMeasurement.h"
#include "DigitalOutput.h"

static uint8_t healthy;
static uint16_t raw[SENSE_COUNT];

void CurrentMonitor_Task(void)
{
    uint32_t over;
    healthy = CurrentMeasurement_Take(raw, &over);
    DigitalOutput_Trip(over);
}

uint8_t CurrentMonitor_IsHealthy(void) { return healthy; }

uint8_t CurrentMonitor_Status(uint8_t number)
{
    if (number == 17U || number == 18U) return 1U;
    return number && number <= SENSE_COUNT && healthy && !DigitalOutput_IsLatched(number);
}

/* Amperes; invalid/unavailable is -1 A. INA181 gain * Rshunt = 100 V/A. */
float CurrentMonitor_GetCurrent(uint8_t number)
{
    if (!healthy || !number || number > SENSE_COUNT) return -1.0f;
    const uint8_t i = number - 1U;
    return CurrentMeasurement_Compensate(i, raw[i]) *
           ((float)ADC_VREF_MV / (100000.0f * ADC_FULL_SCALE));
}
