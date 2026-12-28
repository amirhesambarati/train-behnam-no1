#include "CurrentMonitor.h"
#include "CurrentMeasurement.h"
#include "main.h"
#include <stdio.h>

extern ADC_HandleTypeDef hadc1;

/* Sampling: all 12 channels are read every 10 ms (same period as the
 * measurement history), 5 samples are averaged, so mean_a is refreshed
 * every 50 ms. */
#define CURRENT_MONITOR_SCAN_PERIOD_MS      10U
#define CURRENT_MONITOR_READS_PER_AVERAGE    5U

/* UART report: independent of sampling, printed once per second.
 * One channel line every 25 ms so the UART DMA ring never overflows. */
#define CURRENT_MONITOR_REPORT_PERIOD_MS  1000U
#define CURRENT_MONITOR_PRINT_PERIOD_MS     25U

#define CURRENT_MONITOR_ADC_VREF_V          3.30f

/* Final averaged values in amps, updated every 50 ms. */
volatile float mean_a[CURRENT_MONITOR_CHANNEL_COUNT];

/* Returns the averaged current of one channel in amps.
 * number is 1..12; any other value returns 0.0f. */
float CurrentMonitor_GetCurrent(uint8_t number)
{
    if ((number == 0U) || (number > CURRENT_MONITOR_CHANNEL_COUNT))
    {
        return 0.0f;
    }
    return mean_a[number - 1U];
}

void CurrentMonitor_Task(void)
{
    static uint8_t  sample_started;
    static uint8_t  sample_count;
    static uint32_t last_scan_ms;
    static float    sum_a[CURRENT_MONITOR_CHANNEL_COUNT];
    static HAL_StatusTypeDef window_status[CURRENT_MONITOR_CHANNEL_COUNT];
    static HAL_StatusTypeDef last_status[CURRENT_MONITOR_CHANNEL_COUNT];

    static uint8_t  print_started;
    static uint8_t  print_index;
    static uint32_t report_start_ms;
    static uint32_t last_print_ms;
    static float    print_value[CURRENT_MONITOR_CHANNEL_COUNT];
    static HAL_StatusTypeDef print_status[CURRENT_MONITOR_CHANNEL_COUNT];

    const uint32_t now_ms = HAL_GetTick();

    /* ---------------- Sampling part: every 10 ms ---------------- */
    if ((sample_started == 0U) || ((uint32_t)(now_ms - last_scan_ms) >= CURRENT_MONITOR_SCAN_PERIOD_MS))
    {
        sample_started = 1U;
        last_scan_ms = now_ms;

        for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
        {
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
            else if (window_status[i] == HAL_OK)
            {
                /* Keep the first error of this averaging window. */
                window_status[i] = status;
            }
        }

        ++sample_count;

        if (sample_count >= CURRENT_MONITOR_READS_PER_AVERAGE)
        {
            for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
            {
                last_status[i] = window_status[i];

                if (window_status[i] == HAL_OK)
                {
                    mean_a[i] = sum_a[i] /
                                (float)CURRENT_MONITOR_READS_PER_AVERAGE;
                }

                sum_a[i] = 0.0f;
                window_status[i] = HAL_OK;
            }

            sample_count = 0U;
        }
    }

    /* ---------------- UART report part: every 1000 ms ---------------- */
    if (print_started == 0U)
    {
        /* First call: snapshot mean_a and start the first report. */
        for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
        {
            print_value[i] = mean_a[i];
            print_status[i] = last_status[i];
        }

        print_started = 1U;
        print_index = 0U;
        report_start_ms = now_ms;
        last_print_ms = now_ms;
        return;
    }

    if (print_index >= CURRENT_MONITOR_CHANNEL_COUNT)
    {
        /* All 12 lines of this report sent: wait for the next period. */
        if ((uint32_t)(now_ms - report_start_ms) <
            CURRENT_MONITOR_REPORT_PERIOD_MS)
        {
            return;
        }

        for (uint8_t i = 0U; i < CURRENT_MONITOR_CHANNEL_COUNT; ++i)
        {
            print_value[i] = mean_a[i];
            print_status[i] = last_status[i];
        }

        print_index = 0U;
        report_start_ms = now_ms;
        last_print_ms = now_ms;
        return;
    }

    if ((uint32_t)(now_ms - last_print_ms) < CURRENT_MONITOR_PRINT_PERIOD_MS)
    {
        return;
    }

    {
        const uint8_t i = print_index;

        if (print_status[i] == HAL_OK)
        {
            printf("CH%02u: %+.2f A\r\n",
                   (unsigned int)(i + 1U),
                   (double)print_value[i]);
        }
        else
        {
            printf("CH%02u: READ ERROR (status=%d)\r\n",
                   (unsigned int)(i + 1U),
                   (int)print_status[i]);
        }

        last_print_ms = HAL_GetTick();
        ++print_index;
    }
}
