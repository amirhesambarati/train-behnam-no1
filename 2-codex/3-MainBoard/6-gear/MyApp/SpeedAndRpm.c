#include "SpeedAndRpm.h"
#include "main.h"
#include <float.h>

#define SR_UPDATE_MS 1000u
#define SR_DEFAULT_SLEW 2000.0f
#define SR_AB_EDGES_PER_PULSE 4.0f
#define SR_A_EDGES_PER_PULSE  2.0f

/* Set independently to 1 when the corresponding B wire is absent. */
#ifndef SR_SPEED_A_ONLY
#define SR_SPEED_A_ONLY 0
#endif
#ifndef SR_RPM_A_ONLY
#define SR_RPM_A_ONLY 0
#endif

static const uint8_t a_only[SR_CHANNEL_COUNT] = {
    SR_SPEED_A_ONLY != 0, SR_RPM_A_ONLY != 0
};

/* Set to 1 if the installed speed encoder reports forward as negative. */
#ifndef SR_SPEED_INVERT_DIRECTION
#define SR_SPEED_INVERT_DIRECTION 0
#endif

/* Indexed by (previous AB << 2) | current AB; A leads B for +1. */
static const int8_t speed_step[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

typedef struct {
    GPIO_TypeDef *port;
    uint16_t a;
    uint16_t b;
} SR_Pins;

/* For this board both channels of each encoder are on GPIOD. */
static const SR_Pins pins[SR_CHANNEL_COUNT] = {
    {speed_A_GPIO_Port, speed_A_Pin, speed_B_Pin},
    {rpm_A_GPIO_Port, rpm_A_Pin, rpm_B_Pin}
};

typedef struct {
    volatile uint32_t edges; /* Modulo counter; speed can count down. */
    volatile uint32_t invalid;
    uint8_t previous_ab;
} SR_Decoder;

static SR_Decoder decoder[SR_CHANNEL_COUNT];
static uint32_t previous_edges[SR_CHANNEL_COUNT];
static SR_Reading readings[SR_CHANNEL_COUNT];
static float slew[SR_CHANNEL_COUNT];
static uint32_t last_tick;
static volatile uint8_t ready;

static uint8_t read_ab(const SR_Pins *p)
{
    uint32_t idr = p->port->IDR;
    return (uint8_t)(((idr & p->a) ? 2u : 0u) | ((idr & p->b) ? 1u : 0u));
}

void SR_Init(void)
{
    unsigned i;
    ready = 0u;
    for (i = 0u; i < SR_CHANNEL_COUNT; ++i) {
        decoder[i].edges = 0u;
        decoder[i].invalid = 0u;
        decoder[i].previous_ab = a_only[i] ? 0u : read_ab(&pins[i]);
        previous_edges[i] = 0u;
        readings[i] = (SR_Reading){0};
        slew[i] = SR_DEFAULT_SLEW;
    }
    last_tick = HAL_GetTick();
    ready = 1u;
}

void SR_OnExti(uint16_t gpio_pin)
{
    unsigned i;
    uint8_t previous, current, changed;
    if (!ready) return;

    switch (gpio_pin) {
        case speed_A_Pin:
        case speed_B_Pin: i = SR_SPEED; break;
        case rpm_A_Pin:
        case rpm_B_Pin:   i = SR_RPM; break;
        default: return;
    }

    if (a_only[i]) {
        /* A is configured for both edges; never sample or count B. */
        if (gpio_pin == pins[i].a) ++decoder[i].edges;
        return;
    }

    previous = decoder[i].previous_ab;
    current = read_ab(&pins[i]);
    changed = current ^ previous;
    decoder[i].previous_ab = current;
    if (changed == 1u || changed == 2u) {
        if (i == SR_SPEED) {
            int step = speed_step[(previous << 2) | current];
#if SR_SPEED_INVERT_DIRECTION
            step = -step;
#endif
            if (step > 0) ++decoder[i].edges;
            else --decoder[i].edges;
        } else {
            ++decoder[i].edges;
        }
    } else if (changed == 3u) {
        ++decoder[i].invalid; /* Two bits changed: resync without guessing. */
    }
}

void SR_Task(void)
{
    uint32_t now, elapsed, mask;
    uint32_t edges[SR_CHANNEL_COUNT], invalid[SR_CHANNEL_COUNT];
    unsigned i;
    float seconds;

    if (!ready) return;
    if ((uint32_t)(HAL_GetTick() - last_tick) < SR_UPDATE_MS) return;

    /* Take a consistent snapshot; leave all calculation outside this section. */
    mask = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    for (i = 0u; i < SR_CHANNEL_COUNT; ++i) {
        edges[i] = decoder[i].edges;
        invalid[i] = decoder[i].invalid;
    }
    __set_PRIMASK(mask);

    elapsed = now - last_tick;
    last_tick = now;
    seconds = (float)elapsed * 0.001f;

    for (i = 0u; i < SR_CHANNEL_COUNT; ++i) {
        uint32_t delta = edges[i] - previous_edges[i];
        /* Decode a negative modulo delta without an out-of-range signed cast.
           Net speed movement must be less than 2^31 edges per window. */
        float net_edges = (i == SR_SPEED && !a_only[i] && delta > INT32_MAX)
                        ? -(float)(0u - delta) : (float)delta;
        float edges_per_pulse = a_only[i] ? SR_A_EDGES_PER_PULSE : SR_AB_EDGES_PER_PULSE;
        float raw = net_edges / (edges_per_pulse * seconds);
        float diff = raw - readings[i].filtered_pps;
        float max_step = slew[i] * seconds;
        previous_edges[i] = edges[i];
        readings[i].raw_pps = raw;
        readings[i].window_ms = elapsed;
        readings[i].invalid_transitions = invalid[i];
        if (diff > max_step) readings[i].filtered_pps += max_step;
        else if (diff < -max_step) readings[i].filtered_pps -= max_step;
        else readings[i].filtered_pps = raw;
    }
}

SR_Reading SR_Read(SR_Channel channel)
{
    if ((unsigned)channel >= SR_CHANNEL_COUNT) return (SR_Reading){0};
    return readings[channel];
}

int SR_SetSlewRate(SR_Channel channel, float pps_per_second)
{
    if (!ready || (unsigned)channel >= SR_CHANNEL_COUNT ||
        !(pps_per_second > 0.0f && pps_per_second <= FLT_MAX)) return 0;
    slew[channel] = pps_per_second;
    return 1;
}
