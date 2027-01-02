#include "AnalogInputs.h"


//uint16_t pressure_avg = ain.pressure_filtered[sensor];
//uint16_t joystick_avg = ain.filtered[AIN_JOYSTICK_1_X];
/* Nine readings leave time for the remaining ranks and DMA servicing
 * even when an input changes immediately after its sampling instant. */
#define AIN_FILTER_WINDOW 8u
#define AIN_SCAN_PERIOD_MS 1u
#define AIN_DMA_TIMEOUT_MS 2u
#define AIN_SCAN_MAX_AGE_MS 3u
#define AIN_PRESSURE_MAX_AGE_MS 12u

typedef struct {
    uint16_t samples[AIN_FILTER_WINDOW];
    uint32_t sum;
    uint8_t next;
    uint8_t count;
} MovingAverage;

/* Place in normal DMA-accessible SRAM, not STM32F407 CCM RAM. */
static volatile uint16_t dma_words[AIN_COUNT];
static MovingAverage direct_filters[AIN_COUNT];
static MovingAverage pressure_filters[AIN_PRESSURE_COUNT];
static AIN_Snapshot latest;
static ADC_HandleTypeDef *adc_owner;
static uint32_t scan_tick, start_tick;
static uint32_t pressure_tick[AIN_PRESSURE_COUNT];
static uint8_t mux_index;
static bool have_scan, armed, pending;

static void set_mux(uint8_t address)
{
    const uint32_t c_mask = GPIO_PIN_8 | GPIO_PIN_9;
    uint32_t c_set = ((address & 1u) ? GPIO_PIN_8 : 0u) |
                     ((address & 4u) ? GPIO_PIN_9 : 0u);
    GPIOC->BSRR = c_set | ((c_mask ^ c_set) << 16);
    GPIOA->BSRR = (address & 2u) ? GPIO_PIN_8 : ((uint32_t)GPIO_PIN_8 << 16);
}

static uint16_t smooth(MovingAverage *f, uint16_t sample)
{
    if (f->count == AIN_FILTER_WINDOW) f->sum -= f->samples[f->next];
    else ++f->count;
    f->samples[f->next] = sample;
    f->sum += sample;
    if (++f->next == AIN_FILTER_WINDOW) f->next = 0u;
    return (uint16_t)((f->sum + f->count / 2u) / f->count);
}

HAL_StatusTypeDef AIN_Start(ADC_HandleTypeDef *adc)
{
    if (adc_owner != NULL) return HAL_BUSY;
    if (adc == NULL || adc->Instance != ADC1 || adc->DMA_Handle == NULL ||
        adc->Init.NbrOfConversion != AIN_COUNT ||
        adc->Init.ContinuousConvMode != DISABLE ||
        adc->Init.DMAContinuousRequests != ENABLE ||
        adc->Init.ExternalTrigConv != ADC_SOFTWARE_START ||
        adc->Init.ExternalTrigConvEdge != ADC_EXTERNALTRIGCONVEDGE_NONE ||
        adc->DMA_Handle->Init.Mode != DMA_CIRCULAR ||
        adc->DMA_Handle->Init.MemInc != DMA_MINC_ENABLE ||
        adc->DMA_Handle->Init.PeriphDataAlignment != DMA_PDATAALIGN_HALFWORD ||
        adc->DMA_Handle->Init.MemDataAlignment != DMA_MDATAALIGN_HALFWORD)
        return HAL_ERROR;

    adc_owner = adc;
    set_mux(0u);
    start_tick = HAL_GetTick();
    return HAL_OK;
}

static uint16_t publish_pressure(uint16_t raw, uint32_t now)
{
    uint16_t filtered = smooth(&pressure_filters[mux_index], raw);
    latest.pressure_index = mux_index;
    latest.pressure_raw[mux_index] = raw;
    latest.pressure_filtered[mux_index] = filtered;
    latest.pressure_valid_mask |= (uint8_t)(1u << mux_index);
    pressure_tick[mux_index] = now;
    return filtered;
}

static void publish_scan(uint32_t now)
{
    unsigned i;
    for (i = 0u; i < AIN_COUNT; ++i) {
        uint16_t raw = dma_words[i];
        latest.raw[i] = raw;
        latest.filtered[i] = (i == AIN_PRESSURE_MUX)
            ? publish_pressure(raw, now) : smooth(&direct_filters[i], raw);
    }
    mux_index = (uint8_t)((mux_index + 1u) % AIN_PRESSURE_COUNT);
    set_mux(mux_index);
    scan_tick = now;
    ++latest.scan_count;
    have_scan = true;
}

static bool dma_scan_complete(uint32_t now)
{
    DMA_HandleTypeDef *dma = adc_owner->DMA_Handle;
    uint32_t tc = __HAL_DMA_GET_TC_FLAG_INDEX(dma);
    uint32_t errors = __HAL_DMA_GET_TE_FLAG_INDEX(dma) |
                      __HAL_DMA_GET_DME_FLAG_INDEX(dma) |
                      __HAL_DMA_GET_FE_FLAG_INDEX(dma);
    if (__HAL_ADC_GET_FLAG(adc_owner, ADC_FLAG_OVR) != RESET)
        latest.error |= HAL_ADC_ERROR_OVR;
    if (__HAL_DMA_GET_FLAG(dma, errors) != RESET)
        latest.error |= HAL_ADC_ERROR_DMA;
    if ((now - start_tick) >= AIN_DMA_TIMEOUT_MS)
        latest.error |= AIN_ERROR_TIMING;
    if (latest.error != 0u || __HAL_DMA_GET_FLAG(dma, tc) == RESET)
        return false;
    __HAL_DMA_CLEAR_FLAG(dma, tc | __HAL_DMA_GET_HT_FLAG_INDEX(dma));
    __DMB();
    return true;
}

static bool start_scan(void)
{
    DMA_HandleTypeDef *dma = adc_owner->DMA_Handle;
    if (!armed) {
        /* CubeMX IRQs must be disabled: HAL arms IRQ bits as part of start. */
        if (HAL_ADC_Start_DMA(adc_owner, (uint32_t *)(uintptr_t)dma_words,
                              AIN_COUNT) != HAL_OK) {
            latest.error |= AIN_ERROR_START;
            return false;
        }
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_FE);
        __HAL_ADC_DISABLE_IT(adc_owner, ADC_IT_OVR);
        armed = true;
    } else {
        /* Circular DMA is already armed. CONT=0: one rank sequence only. */
        SET_BIT(adc_owner->Instance->CR2, ADC_CR2_SWSTART);
    }
    return true;
}

void AIN_Task(void)
{
    uint32_t now;
    if (adc_owner == NULL || latest.error != 0u) return;
    now = HAL_GetTick();

    if (pending) {
        if (!dma_scan_complete(now)) return;
        publish_scan(now);
        pending = false;
        start_tick = now; /* Let the new MUX address settle until the next tick. */
    } else if ((now - start_tick) >= AIN_SCAN_PERIOD_MS) {
        start_tick = now;
        pending = start_scan();
    }
}

bool AIN_Read(AIN_Snapshot *out)
{
    uint32_t now;
    unsigned i;
    bool fresh;
    if (out == NULL) return false;
    now = HAL_GetTick();
    *out = latest;
    fresh = have_scan && out->error == 0u && (now - scan_tick) < AIN_SCAN_MAX_AGE_MS;
    if (!fresh) {
        out->pressure_valid_mask = 0u;
        return false;
    }
    for (i = 0u; i < AIN_PRESSURE_COUNT; ++i) {
        if ((now - pressure_tick[i]) >= AIN_PRESSURE_MAX_AGE_MS)
            out->pressure_valid_mask &= (uint8_t)~(1u << i);
    }
    return true;
}
