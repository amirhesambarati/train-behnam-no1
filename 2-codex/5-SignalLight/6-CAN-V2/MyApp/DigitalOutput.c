#include "DigitalOutput.h"

#define PIN(n) { digital_out_##n##_GPIO_Port, digital_out_##n##_Pin }
static const struct { GPIO_TypeDef *port; uint16_t pin; } pins[OUTPUT_COUNT] = {
    PIN(1), PIN(2), PIN(3), PIN(4), PIN(5), PIN(6), PIN(7), PIN(8), PIN(9),
    PIN(10), PIN(11), PIN(12), PIN(13), PIN(14), PIN(15), PIN(16), PIN(17), PIN(18)
};
static struct { OutputCommand cmd; uint32_t phase_since; uint8_t phase; } state[OUTPUT_COUNT];
static uint32_t latched, energized;
static uint8_t initialized;

static void drive(uint8_t i, uint8_t on)
{
    const uint32_t bit = 1UL << i;
    if ((uint8_t)((energized & bit) != 0U) == on) return;
    HAL_GPIO_WritePin(pins[i].port, pins[i].pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (on) energized |= bit; else energized &= ~bit;
}

/* Called after CubeMX enables GPIO clocks. Preload OFF before changing MODER. */
void DigitalOutput_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    for (uint8_t i = 0; i < OUTPUT_COUNT; ++i) {
        HAL_GPIO_WritePin(pins[i].port, pins[i].pin, GPIO_PIN_RESET);
        gpio.Pin = pins[i].pin;
        HAL_GPIO_Init(pins[i].port, &gpio);
    }
    initialized = 1U;
}

void DigitalOutput_AllOff(void)
{
    if (!initialized) return;
    for (uint8_t i = 0; i < OUTPUT_COUNT; ++i) {
        state[i].cmd = OUT_OFF;
        drive(i, 0U);
    }
}

void DigitalOutput_SetCommand(uint8_t number, OutputCommand cmd, uint32_t now)
{
    if (!initialized || !number || number > OUTPUT_COUNT || (unsigned)cmd > OUT_ON) return;
    const uint8_t i = number - 1U;
    if (cmd == OUT_OFF) {
        drive(i, 0U);
        latched &= ~(1UL << i);
    }
    if (state[i].cmd != cmd) {
        state[i].cmd = cmd;
        state[i].phase_since = now;
        state[i].phase = 1U;
    }
}

void DigitalOutput_Trip(uint32_t over_mask)
{
    /* Ignore measurements from channels not currently driven. */
    over_mask &= energized & ((1UL << SENSE_COUNT) - 1UL);
    latched |= over_mask;
    for (uint8_t i = 0; i < SENSE_COUNT; ++i)
        if ((over_mask & (1UL << i)) != 0U) drive(i, 0U);
}

uint8_t DigitalOutput_IsLatched(uint8_t number)
{
    return number && number <= SENSE_COUNT && (latched & (1UL << (number - 1U))) != 0U;
}

void DigitalOutput_Task(uint32_t now, uint8_t sensing_ok)
{
    for (uint8_t i = 0; i < OUTPUT_COUNT; ++i) {
        if (state[i].cmd == OUT_BLINK) {
            const uint32_t elapsed = now - state[i].phase_since;
            if (elapsed >= BLINK_MS) {
                const uint32_t steps = elapsed / BLINK_MS;
                state[i].phase_since += steps * BLINK_MS;
                state[i].phase ^= (uint8_t)(steps & 1U);
            }
        }
        const uint8_t requested = state[i].cmd == OUT_ON ||
            (state[i].cmd == OUT_BLINK && state[i].phase);
        drive(i, requested && (latched & (1UL << i)) == 0U &&
              (i >= SENSE_COUNT || sensing_ok));
    }
}
