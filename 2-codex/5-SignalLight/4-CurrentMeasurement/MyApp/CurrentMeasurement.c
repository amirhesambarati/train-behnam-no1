#include "CurrentMeasurement.h"
#include <stddef.h>

#define CM_INPUT_COUNT          16U
#define CM_ADC_TIMEOUT_MS       10U
#define CM_ADC_FULL_SCALE       4095U
#define CM_ZERO_SCAN_COUNT      64U
#define CM_ZERO_SCAN_PERIOD_MS  50U
#define CM_MEDIAN_SAMPLE_COUNT  5U

#define CM_PROFILE_OFF          0U
#define CM_PROFILE_ON           1U
#define CM_PROFILE_COUNT        2U

#define CM_INA181_GAIN          100.0f
#define CM_INA181_SHUNT_OHMS    1.0f
#define CM_INA181_V_PER_AMP     (CM_INA181_GAIN * CM_INA181_SHUNT_OHMS)

#if defined(ADC_SAMPLETIME_480CYCLES)
#define CM_SAMPLE_TIME         ADC_SAMPLETIME_480CYCLES
#elif defined(ADC_SAMPLETIME_239CYCLES_5)
#define CM_SAMPLE_TIME         ADC_SAMPLETIME_239CYCLES_5
#else
#error "Define CM_SAMPLE_TIME for your STM32 ADC."
#endif


static const uint32_t channels[CM_INPUT_COUNT] =
{
    ADC_CHANNEL_10,  /* CurrentSig1  - PC0 */
    ADC_CHANNEL_11,  /* CurrentSig2  - PC1 */
    ADC_CHANNEL_12,  /* CurrentSig3  - PC2 */
    ADC_CHANNEL_13,  /* CurrentSig4  - PC3 */
    ADC_CHANNEL_0,   /* CurrentSig5  - PA0 */
    ADC_CHANNEL_1,   /* CurrentSig6  - PA1 */
    ADC_CHANNEL_2,   /* CurrentSig7  - PA2 */
    ADC_CHANNEL_3,   /* CurrentSig8  - PA3 */
    ADC_CHANNEL_4,   /* CurrentSig9  - PA4 */
    ADC_CHANNEL_5,   /* CurrentSig10 - PA5 */
    ADC_CHANNEL_6,   /* CurrentSig11 - PA6 */
    ADC_CHANNEL_7,   /* CurrentSig12 - PA7 */
    ADC_CHANNEL_14,  /* CurrentSig13 - PC4 */
    ADC_CHANNEL_15,  /* CurrentSig14 - PC5 */
    ADC_CHANNEL_8,   /* CurrentSig15 - PB0 */
    ADC_CHANNEL_9    /* CurrentSig16 - PB1 */
};

/* Zero offsets in ADC counts: [profile][channel]. */
static float zero_raw[CM_PROFILE_COUNT][CM_INPUT_COUNT];
static const ADC_HandleTypeDef *calibrated_adc[CM_PROFILE_COUNT] = {NULL};
static uint8_t active_profile = CM_PROFILE_OFF;

void CurrentMeasurement_SetAllOnCompensation(uint8_t enabled)
{
    active_profile = (enabled != 0U) ? CM_PROFILE_ON : CM_PROFILE_OFF;
}

HAL_StatusTypeDef CurrentMeasurement_ReadRaw(
    ADC_HandleTypeDef *adc, uint8_t input, uint16_t *raw)
{
    ADC_ChannelConfTypeDef config = {0};
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef stop_status;
    uint16_t sample = 0U;

    if ((adc == NULL) || (raw == NULL) ||
        (input == 0U) || (input > CM_INPUT_COUNT))
    {
        return HAL_ERROR;
    }

    config.Channel = channels[input - 1U];
    config.Rank = 1U;
    config.SamplingTime = CM_SAMPLE_TIME;

    status = HAL_ADC_ConfigChannel(adc, &config);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_ADC_Start(adc);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_ADC_PollForConversion(adc, CM_ADC_TIMEOUT_MS);
    if (status == HAL_OK)
    {
        sample = (uint16_t)HAL_ADC_GetValue(adc);
    }

    stop_status = HAL_ADC_Stop(adc);
    if (status != HAL_OK)
    {
        return status;
    }
    if (stop_status != HAL_OK)
    {
        return stop_status;
    }

    *raw = sample;
    return HAL_OK;
}

static HAL_StatusTypeDef CM_ReadMedianRaw(
    ADC_HandleTypeDef *adc, uint8_t input, uint16_t *median_raw)
{
    uint16_t samples[CM_MEDIAN_SAMPLE_COUNT];

    for (uint8_t i = 0U; i < CM_MEDIAN_SAMPLE_COUNT; ++i)
    {
        HAL_StatusTypeDef status =
            CurrentMeasurement_ReadRaw(adc, input, &samples[i]);

        if (status != HAL_OK)
        {
            return status;
        }

        /* Reject ADC rail readings before applying the median filter. */
/* Allow zero ADC counts; reject the upper ADC rail. */
if (samples[i] >= CM_ADC_FULL_SCALE)
{
    return HAL_ERROR;
}

    }

    for (uint8_t i = 1U; i < CM_MEDIAN_SAMPLE_COUNT; ++i)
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

    *median_raw = samples[CM_MEDIAN_SAMPLE_COUNT / 2U];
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

    if ((adc == NULL) || (all_on >= CM_PROFILE_COUNT))
    {
        return HAL_ERROR;
    }

    /* Keep this profile invalid until all scans succeed. */
    calibrated_adc[all_on] = NULL;

    for (uint16_t scan = 0U; scan < CM_ZERO_SCAN_COUNT; ++scan)
    {
        const uint32_t scan_start_ms = HAL_GetTick();

        for (uint8_t input = 1U; input <= CM_INPUT_COUNT; ++input)
        {
            uint16_t median_raw;
            HAL_StatusTypeDef status =
                CM_ReadMedianRaw(adc, input, &median_raw);

            if (status != HAL_OK)
            {
                return status;
            }

            sum[input - 1U] += median_raw;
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

HAL_StatusTypeDef CurrentMeasurement_ReadINA181(
    ADC_HandleTypeDef *adc, uint8_t input,
    float adc_vref, float *amps)
{
    const uint8_t profile = active_profile;
    uint16_t median_raw;
    float delta_raw;
    HAL_StatusTypeDef status;

    if ((adc == NULL) || (adc != calibrated_adc[profile]) ||
        (amps == NULL) || !(adc_vref > 0.0f) ||
        (input == 0U) || (input > CM_INPUT_COUNT))
    {
        return HAL_ERROR;
    }

    status = CM_ReadMedianRaw(adc, input, &median_raw);
    if (status != HAL_OK)
    {
        return status;
    }

    delta_raw = (float)median_raw - zero_raw[profile][input - 1U];

    *amps = (delta_raw * adc_vref)
          / ((float)CM_ADC_FULL_SCALE * CM_INA181_V_PER_AMP);

    return HAL_OK;
}


