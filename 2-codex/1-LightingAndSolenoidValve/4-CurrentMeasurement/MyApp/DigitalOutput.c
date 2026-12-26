#include "DigitalOutput.h"
#include "main.h"
#include "STM32PrintfUART.h"
#include <stdio.h>

#define DIGITAL_OUTPUT_COUNT       12U

/* 0: ON = HIGH, 1: ON = LOW */
#define DIGITAL_OUTPUT_ACTIVE_LOW  0

#if DIGITAL_OUTPUT_ACTIVE_LOW
#define OUTPUT_ON_STATE   GPIO_PIN_RESET
#define OUTPUT_OFF_STATE  GPIO_PIN_SET
#else
#define OUTPUT_ON_STATE   GPIO_PIN_SET
#define OUTPUT_OFF_STATE  GPIO_PIN_RESET
#endif

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} DigitalOutput_Pin;

static const DigitalOutput_Pin outputs[DIGITAL_OUTPUT_COUNT] =
{
    { digital_out_1_GPIO_Port,  digital_out_1_Pin  }, /* PA8  */
    { digital_out_2_GPIO_Port,  digital_out_2_Pin  }, /* PC9  */
    { digital_out_3_GPIO_Port,  digital_out_3_Pin  }, /* PC8  */
    { digital_out_4_GPIO_Port,  digital_out_4_Pin  }, /* PC7  */
    { digital_out_5_GPIO_Port,  digital_out_5_Pin  }, /* PC6  */
    { digital_out_6_GPIO_Port,  digital_out_6_Pin  }, /* PD15 */
    { digital_out_7_GPIO_Port,  digital_out_7_Pin  }, /* PD14 */
    { digital_out_8_GPIO_Port,  digital_out_8_Pin  }, /* PD13 */
    { digital_out_9_GPIO_Port,  digital_out_9_Pin  }, /* PD9  */
    { digital_out_10_GPIO_Port, digital_out_10_Pin }, /* PD10 */
    { digital_out_11_GPIO_Port, digital_out_11_Pin }, /* PD11 */
    { digital_out_12_GPIO_Port, digital_out_12_Pin }  /* PD12 */
};

static GPIO_PinState DigitalOutput_GetLevel(const DigitalOutput_Pin *output)
{
    /* Read the configured output level, not the input pin level. */
    return ((output->port->ODR & output->pin) != 0U)
           ? GPIO_PIN_SET
           : GPIO_PIN_RESET;
}

static void DigitalOutput_Write(uint8_t number, GPIO_PinState state)
{
    const DigitalOutput_Pin *output;

    if ((number == 0U) || (number > DIGITAL_OUTPUT_COUNT))
    {
        return;
    }

    output = &outputs[number - 1U];

    if (DigitalOutput_GetLevel(output) == state)
    {
        return;
    }

    HAL_GPIO_WritePin(output->port, output->pin, state);

    printf("OUT %u -> %s (%s)\r\n",
           (unsigned int)number,
           (state == OUTPUT_ON_STATE) ? "ON" : "OFF",
           (state == GPIO_PIN_SET) ? "HIGH" : "LOW");
}

void DigitalOutput_On(uint8_t number)
{
    DigitalOutput_Write(number, OUTPUT_ON_STATE);
}

void DigitalOutput_Off(uint8_t number)
{
    DigitalOutput_Write(number, OUTPUT_OFF_STATE);
}

void DigitalOutput_Toggle(uint8_t number)
{
    GPIO_PinState current;

    if ((number == 0U) || (number > DIGITAL_OUTPUT_COUNT))
    {
        return;
    }

    current = DigitalOutput_GetLevel(&outputs[number - 1U]);
    DigitalOutput_Write(number,
                        (current == GPIO_PIN_SET) ? GPIO_PIN_RESET
                                                  : GPIO_PIN_SET);
}

void DigitalOutput_AllOff(void)
{
    uint8_t number;

    for (number = 1U; number <= DIGITAL_OUTPUT_COUNT; ++number)
    {
        DigitalOutput_Off(number);
    }
}
