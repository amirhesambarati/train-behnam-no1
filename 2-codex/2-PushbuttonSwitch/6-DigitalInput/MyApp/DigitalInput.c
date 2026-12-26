#include "DigitalInput.h"
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} DI_Pin;

#define DI_PIN(n) { digital_in_##n##_GPIO_Port, digital_in_##n##_Pin }

static const DI_Pin inputs[DIGITAL_INPUT_COUNT] = {
    DI_PIN(1),  DI_PIN(2),  DI_PIN(3),  DI_PIN(4),
    DI_PIN(5),  DI_PIN(6),  DI_PIN(7),  DI_PIN(8),
    DI_PIN(9),  DI_PIN(10), DI_PIN(11), DI_PIN(12),
    DI_PIN(13), DI_PIN(14)
};

#undef DI_PIN

static uint8_t DI_ReadIndex(uint8_t index)
{
    return (HAL_GPIO_ReadPin(inputs[index].port, inputs[index].pin)
            == GPIO_PIN_SET) ? 1U : 0U;
}

int8_t DI_Read(uint8_t channel)
{
    if (channel == 0U || channel > DIGITAL_INPUT_COUNT) {
        return -1;
    }
    return (int8_t)DI_ReadIndex((uint8_t)(channel - 1U));
}

uint16_t DI_ReadAll(void)
{
    uint16_t mask = 0U;
    uint8_t i;

    for (i = 0U; i < DIGITAL_INPUT_COUNT; ++i) {
        if (DI_ReadIndex(i) != 0U) {
            mask |= (uint16_t)(1UL << i);
        }
    }
    return mask;
}
