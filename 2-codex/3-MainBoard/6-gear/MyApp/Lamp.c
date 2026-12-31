#include "Lamp.h"
#include "CAN.h"
#include "DigitalInputs.h"

#define LAMP_GROUP_COUNT 2u
#define LAMP_OUTPUTS_PER_GROUP 6u
#define LAMP_OUTPUTS_PER_BANK 3u
#define LAMP_PERIOD_MS 1u

#if CANM_OUTPUT_COUNT != (LAMP_GROUP_COUNT * LAMP_OUTPUTS_PER_GROUP) || CANM_PUSH_COUNT < LAMP_GROUP_COUNT
#error "Lamp requires 12 outputs and at least 2 push buttons on the first boards"
#endif

typedef enum {
    LAMP_ALL_OFF = 0,
    LAMP_FIRST_BANK,
    LAMP_SECOND_BANK
} Lamp_State;

static Lamp_State group_state[LAMP_GROUP_COUNT];
static uint8_t last_button[LAMP_GROUP_COUNT];
static uint32_t last_tick;
static bool initialized;
static bool was_inhibited;

static Lamp_State next_state(Lamp_State state)
{
    switch (state) {
        case LAMP_ALL_OFF:    return LAMP_FIRST_BANK;
        case LAMP_FIRST_BANK: return LAMP_SECOND_BANK;
        default:              return LAMP_ALL_OFF;
    }
}

static bool outputs_inhibited(void)
{
    const unsigned start_mask = 1u << DIN_SWITCH_START;
    return ((DIN_Stable.valid_mask & start_mask) == 0u) ||
           (DIN_Stable.state[DIN_SWITCH_START] != 0u);
}

static void apply_commands(bool inhibited)
{
    unsigned group, output;

    for (group = 0u; group < LAMP_GROUP_COUNT; ++group) {
        const Lamp_State state = group_state[group];
        CANM_PushLampCommands[0][group] = (state == LAMP_ALL_OFF) ?
                                          CANM_LAMP_OFF : CANM_LAMP_ON;

        for (output = 0u; output < LAMP_OUTPUTS_PER_GROUP; ++output) {
            const Lamp_State bank = (output < LAMP_OUTPUTS_PER_BANK) ?
                                    LAMP_FIRST_BANK : LAMP_SECOND_BANK;
            CANM_IoCommands[0][group * LAMP_OUTPUTS_PER_GROUP + output] =
                (!inhibited && state == bank) ? 1u : 0u;
        }
    }
}

void Lamp_Init(void)
{
    unsigned group;

    for (group = 0u; group < LAMP_GROUP_COUNT; ++group) {
        group_state[group] = LAMP_ALL_OFF;
        last_button[group] = 0u;
    }
    was_inhibited = outputs_inhibited();
    last_tick = HAL_GetTick();
    apply_commands(true);
    initialized = true;
}

void Lamp_Task(void)
{
    unsigned group;
    uint32_t now;
    bool inhibited;

    if (!initialized) {
        return;
    }
    now = HAL_GetTick();
    if ((uint32_t)(now - last_tick) < LAMP_PERIOD_MS) {
        return;
    }
    last_tick = now;
    inhibited = outputs_inhibited();

    for (group = 0u; group < LAMP_GROUP_COUNT; ++group) {
        /* CAN retains the latest complete response even on a timeout. */
        const uint8_t button = (CANM_PushButtons[0][group] == 1u) ? 1u : 0u;
        /* Track edges even while inhibited; do not replay them on resume. */
        if (!inhibited && !was_inhibited && (last_button[group] == 0u) && (button == 1u)) {
            group_state[group] = next_state(group_state[group]);
        }
        last_button[group] = button;
    }
    was_inhibited = inhibited;
    apply_commands(inhibited);
}
