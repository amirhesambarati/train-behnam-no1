#ifndef PANEL_CONFIG_H
#define PANEL_CONFIG_H
#include "main.h"
#include <stdint.h>
#define PANEL_N 14u
#define PANEL_MASK 0x3FFFu
/* Bench defaults: confirm polarity and calibrate VREF before energizing. */
#define PANEL_ACTIVE_HIGH 1u
#define PANEL_VREF_MV 3300u
#define PANEL_LEASE_MS 10000u
#define PANEL_PAIR_MS 50u
#define PANEL_SEND_MS 50u
#define PANEL_ADC_STALE_MS 3u
#define PANEL_LOG 1
static inline uint32_t Panel_Lock(void) { uint32_t p=__get_PRIMASK(); __disable_irq(); return p; }
static inline void Panel_Unlock(uint32_t p) { __set_PRIMASK(p); }
#endif
