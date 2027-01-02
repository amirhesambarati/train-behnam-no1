#include "Pressure.h"
#include "AnalogInputs.h"

#define SAMPLE_MS       100u
#define ADC_MAX         4095u
#define ZERO_MV         400u  /* 4 mA */
#define SPAN_MV         1600u /* 4 to 20 mA */
#define DISCONNECT_MV   360u  /* 3.6 mA */
#define RECONNECT_MV    380u  /* 3.8 mA */
#define AVG_COUNT       5u

#if PRESSURE_COUNT != AIN_PRESSURE_COUNT
#error Pressure channel count does not match AnalogInputs
#endif
#if PRESSURE_ADC_VREF_MV < 2000u || PRESSURE_ADC_VREF_MV > 5000u
#error PRESSURE_ADC_VREF_MV must be between 2000 and 5000 mV
#endif

typedef struct {
    uint16_t median[3];
    uint16_t avg[AVG_COUNT];
    uint32_t sum;
    uint8_t median_next;
    uint8_t avg_next;
    uint8_t active;
} Pressure_Filter;

static Pressure_Filter filters[PRESSURE_COUNT];
static Pressure_Snapshot latest;
static uint32_t last_sample;
static uint8_t initialized;

static void invalidate(unsigned sensor)
{
    filters[sensor].active = 0u;
    latest.bar[sensor] = PRESSURE_INVALID_BAR;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) b = c;
    return (a > b) ? a : b;
}

static uint32_t filter_sample(Pressure_Filter *f, uint16_t sample)
{
    unsigned i;
    uint16_t middle;
    if (!f->active) {
        /* Seed from the first valid value; never mix in disconnected samples. */
        for (i = 0u; i < 3u; ++i) f->median[i] = sample;
        for (i = 0u; i < AVG_COUNT; ++i) f->avg[i] = sample;
        f->sum = (uint32_t)sample * AVG_COUNT;
        f->median_next = 0u;
        f->avg_next = 0u;
        f->active = 1u;
        return f->sum;
    }

    f->median[f->median_next] = sample;
    if (++f->median_next == 3u) f->median_next = 0u;
    middle = median3(f->median[0], f->median[1], f->median[2]);
    f->sum -= f->avg[f->avg_next];
    f->avg[f->avg_next] = middle;
    f->sum += middle;
    if (++f->avg_next == AVG_COUNT) f->avg_next = 0u;
    return f->sum;
}

static float to_bar(uint32_t sum)
{
    const uint32_t offset = ZERO_MV * (uint32_t)ADC_MAX * AVG_COUNT;
    const uint32_t span = SPAN_MV * (uint32_t)ADC_MAX * AVG_COUNT;
    const uint32_t tenth = (SPAN_MV / 160u) * (uint32_t)ADC_MAX * AVG_COUNT;
    const uint32_t scaled = sum * PRESSURE_ADC_VREF_MV;
    uint32_t tenths;

    if (scaled <= offset) return 0.0f;
    if (scaled >= offset + span) return 16.0f;
    /* The scaled span contains exactly 160 tenths of a bar. */
    tenths = (scaled - offset + tenth / 2u) / tenth;
    return (float)tenths / 10.0f;
}

void Pressure_Init(void)
{
    unsigned sensor;
    for (sensor = 0u; sensor < PRESSURE_COUNT; ++sensor) invalidate(sensor);
    last_sample = HAL_GetTick();
    initialized = 1u;
}

void Pressure_Task(void)
{
    AIN_Snapshot ain;
    uint32_t now;
    unsigned sensor;

    if (!initialized) return;
    now = HAL_GetTick();
    if ((uint32_t)(now - last_sample) < SAMPLE_MS) return;
    last_sample = now;

    if (!AIN_Read(&ain)) {
        for (sensor = 0u; sensor < PRESSURE_COUNT; ++sensor) invalidate(sensor);
        return;
    }

    for (sensor = 0u; sensor < PRESSURE_COUNT; ++sensor) {
        const uint16_t sample = ain.pressure_filtered[sensor];
        const uint32_t threshold = filters[sensor].active ? DISCONNECT_MV : RECONNECT_MV;

        /* Check loop current before the pressure smoothing stage. */
        if (!(ain.pressure_valid_mask & (1u << sensor)) || sample > ADC_MAX ||
            (uint32_t)sample * PRESSURE_ADC_VREF_MV < threshold * ADC_MAX) {
            invalidate(sensor);
        } else {
            latest.bar[sensor] = to_bar(filter_sample(&filters[sensor], sample));
        }
    }
}

Pressure_Snapshot Pressure_Read(void)
{
    Pressure_Snapshot invalid;
    unsigned sensor;
    if (initialized) return latest;
    for (sensor = 0u; sensor < PRESSURE_COUNT; ++sensor) {
        invalid.bar[sensor] = PRESSURE_INVALID_BAR;
    }
    return invalid;
}
