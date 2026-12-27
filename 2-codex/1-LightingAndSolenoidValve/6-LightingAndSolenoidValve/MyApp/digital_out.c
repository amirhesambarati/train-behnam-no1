/**
 * @file    digital_out.c
 * @brief   12 digital outputs, non-blocking GPIO control.
 */
#include "digital_out.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
} do_pin_t;

/* CubeMX user labels: digital_out_1 ... digital_out_12 */
static const do_pin_t s_pins[DIGITAL_OUT_COUNT] =
{
    { digital_out_1_GPIO_Port,  digital_out_1_Pin  },
    { digital_out_2_GPIO_Port,  digital_out_2_Pin  },
    { digital_out_3_GPIO_Port,  digital_out_3_Pin  },
    { digital_out_4_GPIO_Port,  digital_out_4_Pin  },
    { digital_out_5_GPIO_Port,  digital_out_5_Pin  },
    { digital_out_6_GPIO_Port,  digital_out_6_Pin  },
    { digital_out_7_GPIO_Port,  digital_out_7_Pin  },
    { digital_out_8_GPIO_Port,  digital_out_8_Pin  },
    { digital_out_9_GPIO_Port,  digital_out_9_Pin  },
    { digital_out_10_GPIO_Port, digital_out_10_Pin },
    { digital_out_11_GPIO_Port, digital_out_11_Pin },
    { digital_out_12_GPIO_Port, digital_out_12_Pin }
};

static uint8_t s_desired[DIGITAL_OUT_COUNT];
static uint8_t s_fault[DIGITAL_OUT_COUNT];

static void do_write_pin(uint8_t index, uint8_t state)
{
    if (index >= DIGITAL_OUT_COUNT)
    {
        return;
    }
    HAL_GPIO_WritePin(s_pins[index].port, s_pins[index].pin,
                      (state != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void digital_out_init(void)
{
    uint32_t i;
    for (i = 0U; i < DIGITAL_OUT_COUNT; i++)
    {
        s_desired[i] = 0U;
        s_fault[i]   = 0U;
        do_write_pin((uint8_t)i, 0U);
    }
}

void digital_out_apply_rx(const uint8_t rx[DIGITAL_OUT_COUNT])
{
    uint32_t i;

    if (rx == NULL)
    {
        return;
    }

    for (i = 0U; i < DIGITAL_OUT_COUNT; i++)
    {
        uint8_t value = (rx[i] != 0U) ? 1U : 0U;
        s_desired[i] = value;

        /* Receiving 0 clears the short-circuit latch for this channel. */
        if (value == 0U)
        {
            s_fault[i] = 0U;
        }

        do_write_pin((uint8_t)i, (s_fault[i] != 0U) ? 0U : value);
    }
}

void digital_out_report_short(uint8_t index)
{
    if (index >= DIGITAL_OUT_COUNT)
    {
        return;
    }
    s_fault[index] = 1U;
    do_write_pin(index, 0U);
}

uint8_t digital_out_tx_byte(uint8_t index)
{
    if (index >= DIGITAL_OUT_COUNT)
    {
        return 0U;
    }
    if ((s_fault[index] != 0U) || (s_desired[index] == 0U))
    {
        return 0U;
    }
    return 1U;
}

uint8_t digital_out_get_state(uint8_t index)
{
    if (index >= DIGITAL_OUT_COUNT)
    {
        return 0U;
    }
    return (uint8_t)(HAL_GPIO_ReadPin(s_pins[index].port, s_pins[index].pin) == GPIO_PIN_SET);
}

bool digital_out_is_faulted(uint8_t index)
{
    if (index >= DIGITAL_OUT_COUNT)
    {
        return false;
    }
    return (s_fault[index] != 0U);
}
