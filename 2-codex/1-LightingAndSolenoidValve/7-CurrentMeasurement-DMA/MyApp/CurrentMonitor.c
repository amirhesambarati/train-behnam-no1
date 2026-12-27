#include "CurrentMonitor.h"
#include "CurrentMeasurement.h"
#include "main.h"
#include <stdio.h>

extern ADC_HandleTypeDef hadc1;

#define CURRENT_MONITOR_CHANNEL_COUNT       12U
#define CURRENT_MONITOR_READS_PER_REPORT     5U
#define CURRENT_MONITOR_REPORT_PERIOD_MS  1000U
#define CURRENT_MONITOR_SCAN_PERIOD_MS     100U
#define CURRENT_MONITOR_PRINT_PERIOD_MS     25U
#define CURRENT_MONITOR_ADC_VREF_V          3.30f

void CurrentMonitor_Task(void)
{
    enum
    {
        MONITOR_WAIT_REPORT = 0,
        MONITOR_SAMPLE,
        MONITOR_PRINT
    };

    static uint8_t phase = MONITOR_WAIT_REPORT;
    static uint8_t scan_count;
    static uint8_t print_index;
    static uint8_t started;
    static uint32_t report_start_ms;
    static uint32_t last_scan_ms;
    static uint32_t last_print_ms;

    static float sum_a[CURRENT_MONITOR_CHANNEL_COUNT];
    static HAL_StatusTypeDef channel_status[CURRENT_MONITOR_CHANNEL_COUNT];

    const uint32_t now_ms = HAL_GetTick();

    if (phase == MONITOR_WAIT_REPORT)
    {
        if ((started != 0U) &&
            ((uint32_t)(now_ms - report_start_ms) <
             CURRENT_MONITOR_REPORT_PERIOD_MS))
        {
            return;
        }

        started = 1U;
        report_start_ms = now_ms;
        scan_count = 0U;
        print_index = 0U;

        for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
        {
            sum_a[i] = 0.0f;
            channel_status[i] = HAL_OK;
        }

        phase = MONITOR_SAMPLE;
    }

    if (phase == MONITOR_SAMPLE)
    {
        if ((scan_count != 0U) &&
            ((uint32_t)(now_ms - last_scan_ms) <
             CURRENT_MONITOR_SCAN_PERIOD_MS))
        {
            return;
        }

        last_scan_ms = now_ms;

        for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
        {
            /* Keep the first error for this channel for this report. */
            if (channel_status[i] != HAL_OK)
            {
                continue;
            }

            float amps;
            const HAL_StatusTypeDef status = CurrentMeasurement_ReadCC6900(
                &hadc1,
                (uint8_t)(i + 1U),
                CURRENT_MONITOR_ADC_VREF_V,
                &amps);

            if (status == HAL_OK)
            {
                sum_a[i] += amps;
            }
            else
            {
                channel_status[i] = status;
            }
        }

        ++scan_count;

        if (scan_count == CURRENT_MONITOR_READS_PER_REPORT)
        {
            phase = MONITOR_PRINT;
        }

        return;
    }

    if ((print_index != 0U) &&
        ((uint32_t)(now_ms - last_print_ms) <
         CURRENT_MONITOR_PRINT_PERIOD_MS))
    {
        return;
    }

    const uint8_t i = print_index;

    if (channel_status[i] == HAL_OK)
    {
        const float mean_a =
            sum_a[i] / (float)CURRENT_MONITOR_READS_PER_REPORT;

        printf("CH%02u: %+.3f A\r\n",
               (unsigned int)(i + 1U), (double)mean_a);
    }
    else
    {
        printf("CH%02u: READ ERROR (status=%d)\r\n",
               (unsigned int)(i + 1U), (int)channel_status[i]);
    }

    last_print_ms = HAL_GetTick();
    ++print_index;

    if (print_index == CURRENT_MONITOR_CHANNEL_COUNT)
    {
        phase = MONITOR_WAIT_REPORT;
    }
}
