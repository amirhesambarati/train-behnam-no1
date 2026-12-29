#include "CurrentMeasurement.h"

/* Ordinary DMA-accessible SRAM, not the F407 CCM. One scan per half. */
static uint16_t dma_raw[2U * SENSE_COUNT] __ALIGNED(4);
static volatile uint16_t latest[SENSE_COUNT];
static ADC_HandleTypeDef *source;
static volatile uint32_t peak_mask, last_scan;
static volatile uint8_t valid, failed;
static volatile uint16_t zero_raw[SENSE_COUNT];

uint16_t CurrentMeasurement_Compensate(uint8_t index, uint16_t raw)
{
    if (index >= SENSE_COUNT) return 0U;
    const uint16_t zero = zero_raw[index];
    return raw > zero ? (uint16_t)(raw - zero) : 0U;
}

static void publish(const volatile uint16_t *scan)
{
    uint32_t over = 0U;
    for (uint8_t i = 0; i < SENSE_COUNT; ++i) {
        const uint16_t x = scan[i];
        latest[i] = x;
        if ((uint32_t)CurrentMeasurement_Compensate(i, x) * ADC_VREF_MV >
            SHORT_MV * ADC_FULL_SCALE) over |= 1UL << i;
    }
    const uint32_t now = HAL_GetTick();
    if (valid && now - last_scan >= ADC_STALE_MS) failed = 1U;
    peak_mask |= over;
    last_scan = now;
    valid = 1U;
}

HAL_StatusTypeDef CurrentMeasurement_Init(ADC_HandleTypeDef *adc)
{
    if (!adc || !adc->DMA_Handle || source || adc->DMA_Handle->Init.Mode != DMA_CIRCULAR ||
        adc->DMA_Handle->Init.PeriphDataAlignment != DMA_PDATAALIGN_HALFWORD ||
        adc->DMA_Handle->Init.MemDataAlignment != DMA_MDATAALIGN_HALFWORD ||
        adc->DMA_Handle->Init.MemInc != DMA_MINC_ENABLE) return HAL_ERROR;
    source = adc;
    return HAL_ADC_Start_DMA(adc, (uint32_t *)(void *)dma_raw, 2U * SENSE_COUNT);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == source) publish(dma_raw);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == source) publish(dma_raw + SENSE_COUNT);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc == source) failed = 1U;
}

uint8_t CurrentMeasurement_Take(uint16_t raw[SENSE_COUNT], uint32_t *over_mask)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    /* Loss after the first valid scan is sticky; no unattended re-enable. */
    if (valid && now - last_scan >= ADC_STALE_MS) failed = 1U;
    const uint8_t ok = valid && !failed;
    *over_mask = peak_mask;
    peak_mask = 0U;
    if (ok) for (uint8_t i = 0; i < SENSE_COUNT; ++i) raw[i] = latest[i];
    __set_PRIMASK(key);
    return ok;
}

/* Startup only: all outputs must stay OFF and all sensor currents be zero. */
HAL_StatusTypeDef CurrentMeasurement_CalibrateZeroForState(ADC_HandleTypeDef *adc,
                                                           uint8_t all_on)
{
    enum { SAMPLE_COUNT = 32U };
    uint32_t sums[SENSE_COUNT] = {0};
    uint16_t raw[SENSE_COUNT];
    uint32_t ignored_mask;
    if (!adc || adc != source || all_on != 0U) return HAL_ERROR;

    uint32_t previous = HAL_GetTick();
    for (uint8_t n = 0U; n < SAMPLE_COUNT; ++n) {
        uint32_t now;
        do { now = HAL_GetTick(); } while (now == previous);
        previous = now;
        if (!CurrentMeasurement_Take(raw, &ignored_mask)) return HAL_ERROR;
        for (uint8_t i = 0U; i < SENSE_COUNT; ++i) {
            /* Reject substantial voltage on an input that should read zero. */
            if ((uint32_t)raw[i] * ADC_VREF_MV > ADC_ZERO_MAX_MV * ADC_FULL_SCALE)
                return HAL_ERROR;
            sums[i] += raw[i];
        }
    }

    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint8_t ok = !failed && HAL_GetTick() - last_scan < ADC_STALE_MS;
    if (ok) {
        for (uint8_t i = 0U; i < SENSE_COUNT; ++i)
            zero_raw[i] = (uint16_t)((sums[i] + SAMPLE_COUNT / 2U) / SAMPLE_COUNT);
        peak_mask = 0U;
    }
    __set_PRIMASK(key);
    return ok ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef CurrentMeasurement_CalibrateZero(ADC_HandleTypeDef *adc)
{
    return CurrentMeasurement_CalibrateZeroForState(adc, 0U);
}
