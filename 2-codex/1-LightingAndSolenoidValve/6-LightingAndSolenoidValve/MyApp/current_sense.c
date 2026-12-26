#include "current_sense.h"
#include "digital_out.h"
#include "uart.h"
#include <string.h>

#define ADC_UART_PERIOD_MS 5000u

static ADC_HandleTypeDef *adc;
/* DMA must be able to reach this section: ordinary SRAM, NOT CCM. */
static uint16_t samples[DIGITAL_OUT_COUNT];
#if BOARD_UART_DEBUG
static uint16_t latest[DIGITAL_OUT_COUNT];
static uint8_t latest_valid;
static uint32_t report_tick;
#endif
static volatile uint8_t done, irq_fault;
static uint8_t busy, failed, first;
static uint32_t started;

static void fail(void)
{
    failed = 1u;
    DigitalOut_Permit(0u);
}

void CurrentSense_Init(ADC_HandleTypeDef *hadc)
{
    adc = hadc;
    done = irq_fault = busy = failed = 0u;
    first = 1u;
    started = HAL_GetTick() - CURRENT_SENSE_PERIOD_MS;
#if BOARD_UART_DEBUG
    report_tick = started + CURRENT_SENSE_PERIOD_MS;
    latest_valid = 0u;
#endif
    DigitalOut_Permit(0u);
    if (adc == NULL || adc->DMA_Handle == NULL) fail();
}

void CurrentSense_Service(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t low = 0u;
    unsigned i;
    if (failed) return;
    if (irq_fault) { fail(); return; }
    if (busy && done) {
        __DMB();
#if BOARD_UART_DEBUG
        memcpy(latest, samples, sizeof latest);
        latest_valid = 1u;
#endif
        for (i = 0; i < DIGITAL_OUT_COUNT; ++i)
            if (samples[i] < CURRENT_SENSE_THRESHOLD) low |= (uint16_t)(1u << i);
        DigitalOut_Latch(low & DigitalOut_SampleEligible());
        busy = 0u;
        if (irq_fault) { fail(); return; }
        if (first) {
            first = 0u;
            /* Do not replay commands accepted before ADC became operational. */
            DigitalOut_Command(0u);
            DigitalOut_Permit(1u);
        }
    } else if (busy && (uint32_t)(now - started) >= CURRENT_SENSE_DMA_TIMEOUT_MS) {
        fail(); return;
    }
#if BOARD_UART_DEBUG
    {
        const uint32_t elapsed = now - report_tick;
        if (elapsed >= ADC_UART_PERIOD_MS) {
            report_tick += elapsed - elapsed % ADC_UART_PERIOD_MS;
            if (latest_valid) BoardUart_AdcSamples(latest, now);
        }
    }
#endif
    if (!busy && (uint32_t)(now - started) >= CURRENT_SENSE_PERIOD_MS) {
        done = 0u;
        busy = 1u;
        started = now;
        DigitalOut_SampleBegin();
        if (HAL_ADC_Start_DMA(adc, (uint32_t *)(void *)samples, DIGITAL_OUT_COUNT) != HAL_OK)
            fail();
    }
}
uint8_t CurrentSense_Failed(void) { return failed; }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
    if (h == adc) { __DMB(); done = 1u; }
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h)
{
    if (h == adc) irq_fault = 1u;
}
