/**
 * @file    current_sense.c
 * @brief   ADC1 + DMA circular buffer, periodic short-circuit detection.
 */
#include "current_sense.h"
#include "digital_out.h"

extern ADC_HandleTypeDef hadc1;

static uint16_t s_samples[CURRENT_SENSE_COUNT];
static uint8_t  s_short[CURRENT_SENSE_COUNT];
static uint32_t s_last_check_tick;

void current_sense_init(void)
{
    uint32_t i;

    for (i = 0U; i < CURRENT_SENSE_COUNT; i++)
    {
        s_samples[i] = 0U;
        s_short[i]   = 0U;
    }

    s_last_check_tick = HAL_GetTick();

    /* Circular DMA keeps s_samples continuously updated without blocking. */
    (void)HAL_ADC_Start_DMA(&hadc1,
                            (uint32_t *)s_samples,
                            (uint32_t)CURRENT_SENSE_COUNT);
}

void current_sense_task(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t i;

    if ((now - s_last_check_tick) < CURRENT_SENSE_PERIOD_MS)
    {
        return;
    }
    s_last_check_tick = now;

    for (i = 0U; i < CURRENT_SENSE_COUNT; i++)
    {
        if (s_samples[i] < CURRENT_SENSE_THRESHOLD)
        {
            s_short[i] = 1U;
            digital_out_report_short((uint8_t)i);
        }
        else
        {
            s_short[i] = 0U;
        }
    }
}

const uint16_t *current_sense_get_samples(void)
{
    return s_samples;
}

uint16_t current_sense_get_sample(uint8_t index)
{
    if (index >= CURRENT_SENSE_COUNT)
    {
        return 0U;
    }
    return s_samples[index];
}

bool current_sense_is_short(uint8_t index)
{
    if (index >= CURRENT_SENSE_COUNT)
    {
        return false;
    }
    return (s_short[index] != 0U);
}
