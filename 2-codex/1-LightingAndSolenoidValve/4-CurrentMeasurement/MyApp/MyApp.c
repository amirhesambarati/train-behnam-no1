#include "MyApp.h"
#include "CurrentMeasurement.h"
#include "main.h"
#include <stdio.h>
#include "DigitalOutput.h"     

extern ADC_HandleTypeDef hadc1;

#define APP_CHANNEL_COUNT       12U
#define APP_READS_PER_REPORT     5U
#define APP_REPORT_PERIOD_MS  1000U
#define APP_SCAN_PERIOD_MS     100U
#define APP_PRINT_PERIOD_MS     25U
#define APP_ADC_VREF_V          3.30f

void My_App(void)
{
    enum
    {
        APP_WAIT_REPORT = 0,
        APP_SAMPLE,
        APP_PRINT
    };

    static uint8_t phase = APP_WAIT_REPORT;
    static uint8_t scan_count;
    static uint8_t print_index;
    static uint8_t started;
    static uint32_t report_start_ms;
    static uint32_t last_scan_ms;
    static uint32_t last_print_ms;

    static float sum_a[APP_CHANNEL_COUNT];
    static HAL_StatusTypeDef channel_status[APP_CHANNEL_COUNT];

    const uint32_t now_ms = HAL_GetTick();

    if (phase == APP_WAIT_REPORT)
    {
        if ((started != 0U) &&
            ((uint32_t)(now_ms - report_start_ms) < APP_REPORT_PERIOD_MS))
        {
            return;
        }

        started = 1U;
        report_start_ms = now_ms;
        scan_count = 0U;
        print_index = 0U;

        for (uint8_t i = 0U; i < APP_CHANNEL_COUNT; ++i)
        {
            sum_a[i] = 0.0f;
            channel_status[i] = HAL_OK;
        }

        phase = APP_SAMPLE;
    }

    if (phase == APP_SAMPLE)
    {
        if ((scan_count != 0U) &&
            ((uint32_t)(now_ms - last_scan_ms) < APP_SCAN_PERIOD_MS))
        {
            return;
        }

        last_scan_ms = now_ms;

        for (uint8_t i = 0U; i < APP_CHANNEL_COUNT; ++i)
        {
            /* Keep the first error for this channel for this report. */
            if (channel_status[i] != HAL_OK)
            {
                continue;
            }

            float amps;
            const HAL_StatusTypeDef status = CurrentMeasurement_ReadCC6900(
                &hadc1, (uint8_t)(i + 1U), APP_ADC_VREF_V, &amps);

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

        if (scan_count == APP_READS_PER_REPORT)
        {
            phase = APP_PRINT;
        }

        return;
    }

    if ((print_index != 0U) &&
        ((uint32_t)(now_ms - last_print_ms) < APP_PRINT_PERIOD_MS))
    {
        return;
    }

    const uint8_t i = print_index;

    if (channel_status[i] == HAL_OK)
    {
        const float mean_a = sum_a[i] / (float)APP_READS_PER_REPORT;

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

    if (print_index == APP_CHANNEL_COUNT)
    {
        phase = APP_WAIT_REPORT;
    }
}



void My_App_init(void)
{

	DigitalOutput_On(1);
	DigitalOutput_On(2);
	DigitalOutput_On(3);
	DigitalOutput_On(4);
	DigitalOutput_On(5);
	DigitalOutput_On(6);
	DigitalOutput_On(7);
	DigitalOutput_On(8);
	DigitalOutput_On(9);
	DigitalOutput_On(10);
	DigitalOutput_On(11);
	DigitalOutput_On(12);

}

