#include "digital_out.h"
#include "stm32f4xx_hal.h"

/* Physical mapping from CubeMX screenshot. Clocks owned by MX_GPIO_Init. */
static GPIO_TypeDef *const ports[DIGITAL_OUT_COUNT] = {
    GPIOA, GPIOC, GPIOC, GPIOC, GPIOC, GPIOD,
    GPIOD, GPIOD, GPIOD, GPIOD, GPIOD, GPIOD
};
static const uint16_t pins[DIGITAL_OUT_COUNT] = {
    GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_8, GPIO_PIN_7, GPIO_PIN_6,
    GPIO_PIN_15, GPIO_PIN_14, GPIO_PIN_13, GPIO_PIN_9, GPIO_PIN_10,
    GPIO_PIN_11, GPIO_PIN_12
};
static uint16_t command, faults, state, eligible;
static uint8_t enabled;

static void apply(void)
{
    const uint16_t next = enabled ? (command & (uint16_t)~faults) : 0u;
    const uint16_t changed = next ^ state;
    unsigned i;
    eligible &= (uint16_t)~changed;
    /* Break before make for channels changing in the same command. */
    for (i = 0; i < DIGITAL_OUT_COUNT; ++i)
        if ((changed & (uint16_t)~next) & (1u << i))
            HAL_GPIO_WritePin(ports[i], pins[i], GPIO_PIN_RESET);
    for (i = 0; i < DIGITAL_OUT_COUNT; ++i)
        if ((changed & next) & (1u << i))
            HAL_GPIO_WritePin(ports[i], pins[i], GPIO_PIN_SET);
    state = next;
}

void DigitalOut_Init(void)
{
    unsigned i;
    for (i = 0; i < DIGITAL_OUT_COUNT; ++i)
        HAL_GPIO_WritePin(ports[i], pins[i], GPIO_PIN_RESET);
    command = faults = state = eligible = 0u;
    enabled = 0u;
}
void DigitalOut_Command(uint16_t bits)
{
    command = bits & DIGITAL_OUT_MASK;
    faults &= command; /* Only a validated command containing zero re-arms. */
    apply();
}
void DigitalOut_Latch(uint16_t bits) { faults |= bits & state; apply(); }
void DigitalOut_Permit(uint8_t permit) { enabled = permit; apply(); }
uint16_t DigitalOut_State(void) { return state; }
uint16_t DigitalOut_Faults(void) { return faults; }
void DigitalOut_SampleBegin(void) { eligible = state; }
uint16_t DigitalOut_SampleEligible(void) { return eligible; }
