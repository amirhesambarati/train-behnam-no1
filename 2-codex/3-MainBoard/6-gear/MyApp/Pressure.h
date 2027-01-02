#ifndef PRESSURE_H
#define PRESSURE_H


//Pressure_Snapshot pressure = Pressure_Read();
//float pressure_bar = pressure.bar[sensor];  /* sensor: 0 ?? 7 */

//if (pressure_bar != PRESSURE_INVALID_BAR) {
    /* ?? ????? ????? ??????? ????. */
//}

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PRESSURE_COUNT       8u
#define PRESSURE_INVALID_BAR (-1.0f)

/* Override globally to match the measured ADC reference. */
#ifndef PRESSURE_ADC_VREF_MV
#define PRESSURE_ADC_VREF_MV 3300u
#endif

typedef struct {
    float bar[PRESSURE_COUNT]; /* Rounded to 0.1 bar; -1.0 if invalid. */
} Pressure_Snapshot;

/* Main context only. Initialize after successful AIN_Start(). */
void Pressure_Init(void);
/* Call frequently after AIN_Task(); samples once per 100 ms, no catch-up. */
void Pressure_Task(void);
/* Value copy; all channels are invalid before initialization. */
Pressure_Snapshot Pressure_Read(void);

#ifdef __cplusplus
}
#endif
#endif
