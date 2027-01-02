#ifndef GEAR_H
#define GEAR_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef GEAR_MIN_RPM_PPS
#define GEAR_MIN_RPM_PPS 100.0f
#endif

#ifndef GEAR_MAX_SHIFT_SPEED_PPS
#define GEAR_MAX_SHIFT_SPEED_PPS 5.0f
#endif

typedef enum {
    GEAR_NEUTRAL = 0,
    GEAR_DRIVE,
    GEAR_REVERSE
} Gear_Position;

typedef struct {
    Gear_Position current;        /* Command, not physical feedback. */
    Gear_Position previous;       /* Command before the latest change. */
    Gear_Position last_engaged;   /* Last non-neutral command. */
} Gear_Status;

/* Main context only. Call after CANM_Init, DIN_InitDefault and SR_Init. */
void Gear_Init(void);
void Gear_Task(void);
Gear_Status Gear_Read(void);

#ifdef __cplusplus
}
#endif
#endif
