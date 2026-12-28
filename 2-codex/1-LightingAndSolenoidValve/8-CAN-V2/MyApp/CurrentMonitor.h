#ifndef CURRENT_MONITOR_H
#define CURRENT_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* Number of current channels monitored on this board. */
#define CURRENT_MONITOR_CHANNEL_COUNT       12U

/* Final averaged current values in amps, one per channel.
 * Index 0 is CH01 ... index 11 is CH12.
 * Updated every CURRENT_MONITOR_AVERAGE_PERIOD_MS (50 ms) by
 * CurrentMonitor_Task(); other modules may read it at any time. */
extern volatile float mean_a[CURRENT_MONITOR_CHANNEL_COUNT];

/* Non-blocking task: samples all channels every 10 ms, averages 5 samples
 * into mean_a every 50 ms, and prints the values over UART once per second. */
void CurrentMonitor_Task(void);

/* Returns the averaged current of channel number (1..12) in amps.
 * Out-of-range numbers return 0.0f. */
float CurrentMonitor_GetCurrent(uint8_t number);

#ifdef __cplusplus
}
#endif

#endif /* CURRENT_MONITOR_H */
