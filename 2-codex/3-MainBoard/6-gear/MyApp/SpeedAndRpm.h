#ifndef SPEED_AND_RPM_H
#define SPEED_AND_RPM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SR_SPEED = 0,
    SR_RPM,
    SR_CHANNEL_COUNT
} SR_Channel;

/* Build options: define SR_SPEED_A_ONLY=1 and/or SR_RPM_A_ONLY=1
   when B is absent. A must still use EXTI on both edges. */
typedef struct {
    float raw_pps;      /* Signed net PPS only for SR_SPEED in A/B mode. */
    float filtered_pps; /* Same units, with slew limiting across zero. */
    uint32_t invalid_transitions; /* Cumulative; not a complete measure of lost edges. */
    uint32_t window_ms;           /* Zero until first measurement. */
} SR_Reading;

/* Main context only. Initialize once after MX_GPIO_Init(). */
void SR_Init(void);
void SR_Task(void);
SR_Reading SR_Read(SR_Channel channel);

/* Positive rate in PPS per second. Returns 1 on success, 0 on invalid input. */
int SR_SetSlewRate(SR_Channel channel, float pps_per_second);

/* ISR context: forward the individual pin argument from HAL's EXTI callback. */
void SR_OnExti(uint16_t gpio_pin);

#ifdef __cplusplus
}
#endif
#endif
