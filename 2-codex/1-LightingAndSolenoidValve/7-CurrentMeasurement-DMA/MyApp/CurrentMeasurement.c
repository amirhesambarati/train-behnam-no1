#include "CurrentMeasurement.h"
#include <stddef.h>

#define CM_INPUT_COUNT          12U
#define CM_ADC_TIMEOUT_MS       10U
#define CM_ADC_FULL_SCALE       4095U
#define CM_ZERO_SCAN_COUNT      64U
#define CM_ZERO_SCAN_PERIOD_MS  50U
#define CM_MEDIAN_SAMPLE_COUNT  5U

/* One complete scan of all 12 inputs is stored every 10 ms. */
#define CM_READ_PERIOD_MS       10U

#define CM_PROFILE_OFF          0U
#define CM_PROFILE_ON           1U
#define CM_PROFILE_COUNT        2U

/* Nominal CC6900SO-30A sensitivity at the sensor output, at 5 V. */
#define CM_CC6900_V_PER_AMP     0.06187f

/* Sampling time (144 cycles), scan mode, continuous conversion and the rank
 * order are configured in CubeMX (ADC1 -> Parameter Settings).
 * Rank 1..12 must be IN10, IN11, IN12, IN13, IN0, IN1, IN2, IN3, IN4, IN5,
 * IN6, IN7 (PC0..PC3, PA0..PA7) so that rank N matches input N (1..12).
 */

/* Circular DMA buffer holding two scans. The first half is copied at the
 * half-transfer event, the second half at the transfer-complete event.
 * Each half always contains all 12 inputs of one complete scan, so the
 * consumer never sees a partially updated scan. */
#define CM_DMA_LENGTH           (CM_INPUT_COUNT * 2U)

static ADC_HandleTypeDef *cm_adc = NULL;

/* Written by DMA. */
static uint16_t cm_dma_buf[CM_DMA_LENGTH];

/* Latest complete scan, written only by the DMA callbacks. */
static volatile uint16_t cm_scan[CM_INPUT_COUNT];
static volatile uint32_t cm_scan_seq = 0U;

/* History of complete scans, filled by CurrentMeasurement_Task().
 * [CM_MEDIAN_SAMPLE_COUNT][input] */
static uint16_t cm_history[CM_MEDIAN_SAMPLE_COUNT][CM_INPUT_COUNT];
static uint8_t cm_history_count = 0U;
static uint8_t cm_history_head = 0U;
static uint8_t cm_task_started = 0U;
static uint32_t cm_last_read_ms = 0U;

/* Zero offsets in ADC counts: [profile][channel]. */
static float zero_raw[CM_PROFILE_COUNT][CM_INPUT_COUNT];
static const ADC_HandleTypeDef *calibrated_adc[CM_PROFILE_COUNT] = {NULL};
static uint8_t active_profile = CM_PROFILE_OFF;

/* Copies one complete scan out of the DMA buffer. Called from interrupt
 * context at the half-transfer and transfer-complete events. */
static void CM_StoreScan(const uint16_t *source)
{
    for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
    {
        cm_scan[i] = source[i];
    }

    ++cm_scan_seq;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if ((cm_adc == NULL) || (hadc != cm_adc))
    {
        return;
    }

    CM_StoreScan(&cm_dma_buf[0]);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if ((cm_adc == NULL) || (hadc != cm_adc))
    {
        return;
    }

    CM_StoreScan(&cm_dma_buf[CM_INPUT_COUNT]);
}

HAL_StatusTypeDef CurrentMeasurement_Init(ADC_HandleTypeDef *adc)
{
    if (adc == NULL)
    {
        return HAL_ERROR;
    }

    cm_adc = adc;
    cm_scan_seq = 0U;
    cm_history_count = 0U;
    cm_history_head = 0U;
    cm_task_started = 0U;

    /* Continuous circular DMA over two scans. */
    return HAL_ADC_Start_DMA(adc, (uint32_t *)cm_dma_buf, CM_DMA_LENGTH);
}

/* Waits for the next complete scan. Used only by the blocking startup
 * calibration; never called from the main loop. */
static HAL_StatusTypeDef CM_GetFreshScan(
    uint16_t out[CM_INPUT_COUNT], uint32_t *last_seq)
{
    const uint32_t start_ms = HAL_GetTick();

    for (;;)
    {
        uint32_t seq;

        __disable_irq();
        seq = cm_scan_seq;
        if (seq != *last_seq)
        {
            for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
            {
                out[i] = cm_scan[i];
            }
            *last_seq = seq;
            __enable_irq();
            return HAL_OK;
        }
        __enable_irq();

        if ((uint32_t)(HAL_GetTick() - start_ms) >= CM_ADC_TIMEOUT_MS)
        {
            return HAL_TIMEOUT;
        }
    }
}

/* Median of five consecutive complete scans, one sample per input. */
static HAL_StatusTypeDef CM_CollectMedian(
    uint16_t median_out[CM_INPUT_COUNT], uint32_t *last_seq)
{
    uint16_t samples[CM_MEDIAN_SAMPLE_COUNT][CM_INPUT_COUNT];

    for (uint8_t s = 0U; s < CM_MEDIAN_SAMPLE_COUNT; ++s)
    {
        const HAL_StatusTypeDef status = CM_GetFreshScan(samples[s], last_seq);

        if (status != HAL_OK)
        {
            return status;
        }

        /* Reject ADC rail readings before applying the median filter. */
        for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
        {
            if ((samples[s][i] == 0U) ||
                (samples[s][i] >= CM_ADC_FULL_SCALE))
            {
                return HAL_ERROR;
            }
        }
    }

    for (uint8_t ch = 0U; ch < CM_INPUT_COUNT; ++ch)
    {
        uint16_t values[CM_MEDIAN_SAMPLE_COUNT];

        for (uint8_t s = 0U; s < CM_MEDIAN_SAMPLE_COUNT; ++s)
        {
            values[s] = samples[s][ch];
        }

        for (uint8_t i = 1U; i < CM_MEDIAN_SAMPLE_COUNT; ++i)
        {
            const uint16_t value = values[i];
            uint8_t j = i;

            while ((j > 0U) && (values[j - 1U] > value))
            {
                values[j] = values[j - 1U];
                --j;
            }

            values[j] = value;
        }

        median_out[ch] = values[CM_MEDIAN_SAMPLE_COUNT / 2U];
    }

    return HAL_OK;
}

void CurrentMeasurement_Task(void)
{
    uint16_t scan[CM_INPUT_COUNT];

    if (cm_adc == NULL)
    {
        return;
    }

    const uint32_t now_ms = HAL_GetTick();

    if ((cm_task_started != 0U) &&
        ((uint32_t)(now_ms - cm_last_read_ms) < CM_READ_PERIOD_MS))
    {
        return;
    }

    /* No complete scan yet. */
    if (cm_scan_seq == 0U)
    {
        return;
    }

    /* Take the newest complete scan (all 12 inputs belong to one scan). */
    __disable_irq();
    for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
    {
        scan[i] = cm_scan[i];
    }
    __enable_irq();

    cm_task_started = 1U;
    cm_last_read_ms = now_ms;

    for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
    {
        cm_history[cm_history_head][i] = scan[i];
    }

    cm_history_head = (uint8_t)((cm_history_head + 1U)
                                % CM_MEDIAN_SAMPLE_COUNT);

    if (cm_history_count < CM_MEDIAN_SAMPLE_COUNT)
    {
        ++cm_history_count;
    }
}

void CurrentMeasurement_SetAllOnCompensation(uint8_t enabled)
{
    active_profile = (enabled != 0U) ? CM_PROFILE_ON : CM_PROFILE_OFF;
}

HAL_StatusTypeDef CurrentMeasurement_ReadRaw(
    ADC_HandleTypeDef *adc, uint8_t input, uint16_t *raw)
{
    if ((adc == NULL) || (adc != cm_adc) || (raw == NULL) ||
        (input == 0U) || (input > CM_INPUT_COUNT))
    {
        return HAL_ERROR;
    }

    if (cm_history_count == 0U)
    {
        return HAL_BUSY;
    }

    const uint8_t newest = (uint8_t)((cm_history_head
                                      + CM_MEDIAN_SAMPLE_COUNT - 1U)
                                     % CM_MEDIAN_SAMPLE_COUNT);

    *raw = cm_history[newest][input - 1U];
    return HAL_OK;
}

/* Median of the newest complete scans kept in the history. */
static HAL_StatusTypeDef CM_MedianFromHistory(
    uint8_t input, uint16_t *median_raw)
{
    uint16_t samples[CM_MEDIAN_SAMPLE_COUNT];
    const uint8_t count = cm_history_count;

    if (count == 0U)
    {
        return HAL_BUSY;
    }

    for (uint8_t i = 0U; i < count; ++i)
    {
        const uint8_t index = (uint8_t)((cm_history_head
                                         + CM_MEDIAN_SAMPLE_COUNT - 1U - i)
                                        % CM_MEDIAN_SAMPLE_COUNT);

        samples[i] = cm_history[index][input - 1U];

        /* Reject ADC rail readings before applying the median filter. */
        if ((samples[i] == 0U) || (samples[i] >= CM_ADC_FULL_SCALE))
        {
            return HAL_ERROR;
        }
    }

    for (uint8_t i = 1U; i < count; ++i)
    {
        const uint16_t value = samples[i];
        uint8_t j = i;

        while ((j > 0U) && (samples[j - 1U] > value))
        {
            samples[j] = samples[j - 1U];
            --j;
        }

        samples[j] = value;
    }

    *median_raw = samples[count / 2U];
    return HAL_OK;
}

HAL_StatusTypeDef CurrentMeasurement_ReadAmps(
    ADC_HandleTypeDef *adc, uint8_t input,
    float vref, float zero_v, float volts_per_amp, float *amps)
{
    uint16_t raw;
    HAL_StatusTypeDef status;

    if ((amps == NULL) || !(vref > 0.0f) || !(volts_per_amp > 0.0f))
    {
        return HAL_ERROR;
    }

    status = CurrentMeasurement_ReadRaw(adc, input, &raw);
    if (status != HAL_OK)
    {
        return status;
    }

    if (raw >= CM_ADC_FULL_SCALE)
    {
        return HAL_ERROR;
    }

    *amps = (((float)raw * vref / (float)CM_ADC_FULL_SCALE) - zero_v)
            / volts_per_amp;

    return HAL_OK;
}

HAL_StatusTypeDef CurrentMeasurement_CalibrateZeroForState(
    ADC_HandleTypeDef *adc, uint8_t all_on)
{
    uint32_t sum[CM_INPUT_COUNT] = {0U};
    uint32_t last_seq;

    if ((adc == NULL) || (adc != cm_adc) || (all_on >= CM_PROFILE_COUNT))
    {
        return HAL_ERROR;
    }

    /* Keep this profile invalid until all scans succeed. */
    calibrated_adc[all_on] = NULL;

    __disable_irq();
    last_seq = cm_scan_seq;
    __enable_irq();

    for (uint16_t scan = 0U; scan < CM_ZERO_SCAN_COUNT; ++scan)
    {
        const uint32_t scan_start_ms = HAL_GetTick();
        uint16_t median_raw[CM_INPUT_COUNT];
        const HAL_StatusTypeDef status =
            CM_CollectMedian(median_raw, &last_seq);

        if (status != HAL_OK)
        {
            return status;
        }

        for (uint8_t i = 0U; i < CM_INPUT_COUNT; ++i)
        {
            sum[i] += median_raw[i];
        }

        /* Startup calibration only; no delay after the last scan. */
        if ((scan + 1U) < CM_ZERO_SCAN_COUNT)
        {
            const uint32_t elapsed_ms = HAL_GetTick() - scan_start_ms;

            if (elapsed_ms < CM_ZERO_SCAN_PERIOD_MS)
            {
                HAL_Delay(CM_ZERO_SCAN_PERIOD_MS - elapsed_ms);
            }
        }
    }

    for (uint8_t index = 0U; index < CM_INPUT_COUNT; ++index)
    {
        zero_raw[all_on][index] =
            (float)sum[index] / (float)CM_ZERO_SCAN_COUNT;
    }

    calibrated_adc[all_on] = adc;
    return HAL_OK;
}

HAL_StatusTypeDef CurrentMeasurement_CalibrateZero(ADC_HandleTypeDef *adc)
{
    return CurrentMeasurement_CalibrateZeroForState(adc, CM_PROFILE_OFF);
}

HAL_StatusTypeDef CurrentMeasurement_ReadCC6900(
    ADC_HandleTypeDef *adc, uint8_t input, float vref, float *amps)
{
    const uint8_t profile = active_profile;
    uint16_t median_raw;
    HAL_StatusTypeDef status;

    if ((adc == NULL) || (adc != calibrated_adc[profile]) ||
        (amps == NULL) || !(vref > 0.0f) ||
        (input == 0U) || (input > CM_INPUT_COUNT))
    {
        return HAL_ERROR;
    }

    status = CM_MedianFromHistory(input, &median_raw);
    if (status != HAL_OK)
    {
        return status;
    }

    const float delta_raw =
        (float)median_raw - zero_raw[profile][input - 1U];

    const float current_a = (delta_raw * vref)
        / ((float)CM_ADC_FULL_SCALE * CM_CC6900_V_PER_AMP);

    /* On CH01, the defined positive direction lowers the ADC reading. */
    *amps = (input == 1U) ? -current_a : current_a;

    return HAL_OK;
}
