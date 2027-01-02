#include "Gear.h"
#include "CAN.h"
#include "DigitalInputs.h"
#include "SpeedAndRpm.h"
#include <math.h>
#include <stdint.h>

#define GEAR_NODE 1u
#define GEAR_DEBOUNCE_SAMPLES 100u

enum { BUTTON_D, BUTTON_N, BUTTON_R, BUTTON_COUNT };

typedef struct {
    uint8_t stable;
    uint8_t candidate;
    uint16_t count;
} Gear_Button;

static Gear_Button buttons[BUTTON_COUNT];
static Gear_Status status;
static uint32_t last_sample;
static uint8_t initialized;

static uint8_t rising_edge(Gear_Button *b, uint8_t sample)
{
    if (sample != b->candidate) {
        b->candidate = sample;
        b->count = 1u;
    } else if (b->count < GEAR_DEBOUNCE_SAMPLES) {
        ++b->count;
    }
    if (b->count == GEAR_DEBOUNCE_SAMPLES && b->stable != b->candidate) {
        b->stable = b->candidate;
        return b->stable;
    }
    return 0u;
}

static void set_command(Gear_Position next)
{
    if (next != status.current) {
        status.previous = status.current;
        status.current = next;
        if (next != GEAR_NEUTRAL) status.last_engaged = next;
    }
    /* Clear the opposite direction before setting the requested one. */
    if (next != GEAR_DRIVE) CANM_IoCommands[GEAR_NODE][0] = 0u;
    if (next != GEAR_REVERSE) CANM_IoCommands[GEAR_NODE][1] = 0u;
    if (next == GEAR_DRIVE) CANM_IoCommands[GEAR_NODE][0] = 1u;
    if (next == GEAR_REVERSE) CANM_IoCommands[GEAR_NODE][1] = 1u;
}

static void set_lamp(unsigned lamp)
{
    unsigned i;
    for (i = 0u; i < BUTTON_COUNT; ++i) {
        if (i != lamp) CANM_PushLampCommands[GEAR_NODE][i] = 0u;
    }
    CANM_PushLampCommands[GEAR_NODE][lamp] = 1u;
}

void Gear_Init(void)
{
    unsigned i;
    for (i = 0u; i < BUTTON_COUNT; ++i) {
        /* Require a confirmed release before accepting a press at startup. */
        buttons[i].stable = 1u;
        buttons[i].candidate = 1u;
        buttons[i].count = 0u;
    }
    status.current = GEAR_NEUTRAL;
    status.previous = GEAR_NEUTRAL;
    status.last_engaged = GEAR_NEUTRAL;
    set_command(GEAR_NEUTRAL);
    /* Wait for the first task sample before displaying feedback. */
    for (i = 0u; i < BUTTON_COUNT; ++i) CANM_PushLampCommands[GEAR_NODE][i] = 0u;
    last_sample = HAL_GetTick();
    initialized = 1u;
}

void Gear_Task(void)
{
    uint32_t now;
    uint8_t edge[BUTTON_COUNT];
    uint8_t d, r;
    unsigned i;
    SR_Reading rpm, speed;
    Gear_Position requested, reference;

    if (!initialized) return;
    now = HAL_GetTick();
    if ((uint32_t)(now - last_sample) < 10u) return;
    /* Never fabricate samples when a main-loop iteration is late. */
    last_sample = now;
    for (i = 0u; i < BUTTON_COUNT; ++i) {
        edge[i] = rising_edge(&buttons[i], CANM_PushButtons[GEAR_NODE][i] == 1u);
    }

    d = DIN_Stable.state[DIN_DIRECTION_D] != 0u;
    r = DIN_Stable.state[DIN_DIRECTION_R] != 0u;
    set_lamp(d == r ? BUTTON_N : (d ? BUTTON_D : BUTTON_R));

    rpm = SR_Read(SR_RPM);
    if (!rpm.window_ms || !(rpm.filtered_pps > GEAR_MIN_RPM_PPS) ||
        (d && r) || edge[BUTTON_N] || (edge[BUTTON_D] && edge[BUTTON_R])) {
        set_command(GEAR_NEUTRAL);
        return;
    }
    if (!edge[BUTTON_D] && !edge[BUTTON_R]) return;
    requested = edge[BUTTON_D] ? GEAR_DRIVE : GEAR_REVERSE;
    if (requested == status.current) return;

    /* Preserve direction history through Neutral. Also honor live feedback
       if it still indicates the opposite direction. */
    reference = status.last_engaged;
    if (reference != requested || (requested == GEAR_DRIVE ? r : d)) {
        speed = SR_Read(SR_SPEED);
        if (!speed.window_ms || !(fabsf(speed.filtered_pps) < GEAR_MAX_SHIFT_SPEED_PPS)) return;
    }
    set_command(requested);
}

Gear_Status Gear_Read(void)
{
    return status;
}
