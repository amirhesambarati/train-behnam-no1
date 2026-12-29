#ifndef CURRENT_MONITOR_H
#define CURRENT_MONITOR_H
#include "BoardConfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call from the main loop to consume scans and enforce current trips. */
void CurrentMonitor_Task(void);
uint8_t CurrentMonitor_IsHealthy(void);
/* Protocol status: 1 = OK, 0 = fault. Outputs 17 and 18 always report 1. */
uint8_t CurrentMonitor_Status(uint8_t number);
/* Latest current in amps, not averaged. -1.0f if invalid/unavailable. */
float CurrentMonitor_GetCurrent(uint8_t number);

#ifdef __cplusplus
}
#endif

#endif
