#include "DigitalInputs.h"
#include "main.h"  /* CubeMX GPIO labels */
#include <stddef.h>

//if ((DIN_Stable.valid_mask & (1u << DIN_SWITCH_START)) != 0u) {
//    uint8_t start_active = DIN_Stable.state[DIN_SWITCH_START];
    /* 1 = ????? 0 = ??????? */
//}

/* Board defaults, in DIN_Input order. Adjust labels and polarity here. */
static const DIN_PinConfig digital_pins[DIN_COUNT] = {
    { switch_on_GPIO_Port,    switch_on_Pin,    GPIO_PIN_SET },
    { switch_start_GPIO_Port, switch_start_Pin, GPIO_PIN_SET },
    { direction_R_GPIO_Port,  direction_R_Pin,  GPIO_PIN_SET },
    { direction_N_GPIO_Port,  direction_N_Pin,  GPIO_PIN_SET },
    { direction_D_GPIO_Port,  direction_D_Pin,  GPIO_PIN_SET }
};

#define DIN_SAMPLE_PERIOD_MS  1u
#define DIN_CONFIRM_SAMPLES   5u

typedef struct {
    uint8_t candidate;
    uint8_t count;
} DIN_Debounce;

DIN_Snapshot DIN_Stable;

static DIN_PinConfig config[DIN_COUNT];
static DIN_Debounce debounce[DIN_COUNT];
static uint32_t last_sample_tick;
static uint8_t initialized;

static uint8_t pin_config_valid(const DIN_PinConfig *pin)
{
    return (pin->port != NULL) && (pin->pin != 0u) &&
           ((pin->pin & (pin->pin - 1u)) == 0u) &&
           ((pin->active_level == GPIO_PIN_SET) ||
            (pin->active_level == GPIO_PIN_RESET));
}

static uint8_t read_active(unsigned int index)
{
    const DIN_PinConfig *pin = &config[index];
    return (uint8_t)(HAL_GPIO_ReadPin(pin->port, pin->pin) == pin->active_level);
}

static void debounce_sample(unsigned int index, uint8_t sample)
{
    DIN_Debounce *filter = &debounce[index];

    if ((filter->count == 0u) || (filter->candidate != sample)) {
        filter->candidate = sample;
        filter->count = 1u;
    } else if (filter->count < DIN_CONFIRM_SAMPLES) {
        ++filter->count;
    }

    if (filter->count == DIN_CONFIRM_SAMPLES) {
        DIN_Stable.state[index] = filter->candidate;
        DIN_Stable.valid_mask |= (uint8_t)(1u << index);
    }
}

HAL_StatusTypeDef DIN_Init(const DIN_PinConfig pins[DIN_COUNT])
{
    unsigned int i;

    initialized = 0u;
    DIN_Stable.valid_mask = 0u;
    for (i = 0u; i < DIN_COUNT; ++i) {
        DIN_Stable.state[i] = 0u;
        debounce[i].count = 0u;
    }

    if (pins == NULL) {
        return HAL_ERROR;
    }
    for (i = 0u; i < DIN_COUNT; ++i) {
        if (!pin_config_valid(&pins[i])) {
            return HAL_ERROR;
        }
        config[i] = pins[i];
    }

    last_sample_tick = HAL_GetTick();
    initialized = 1u;
    return HAL_OK;
}

HAL_StatusTypeDef DIN_InitDefault(void)
{
    return DIN_Init(digital_pins);
}

void DIN_Task(void)
{
    uint32_t now;
    unsigned int i;

    if (initialized == 0u) {
        return;
    }
    now = HAL_GetTick();
    if ((uint32_t)(now - last_sample_tick) < DIN_SAMPLE_PERIOD_MS) {
        return;
    }
    /* Never count missed ticks as additional physical samples. */
    last_sample_tick = now;
    for (i = 0u; i < DIN_COUNT; ++i) {
        debounce_sample(i, read_active(i));
    }
}
