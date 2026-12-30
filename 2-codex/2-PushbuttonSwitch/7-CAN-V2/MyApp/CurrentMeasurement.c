#include "CurrentMeasurement.h"
#include "DigitalOutput.h"
/* DMA-accessible SRAM, not CCM. Two complete rank-ordered scans. */
__ALIGNED(4) static volatile uint16_t dma[2][PANEL_N];
static volatile uint16_t latest[PANEL_N];
static volatile uint32_t stamp, sequence;
static volatile uint8_t seen, failed;
static ADC_HandleTypeDef *source;
static uint16_t raw[PANEL_N], filtered[PANEL_N], hist[7][PANEL_N];
static uint32_t used;
static unsigned pos, count;
HAL_StatusTypeDef CM_Start(ADC_HandleTypeDef *adc) {
    source=adc;
    HAL_StatusTypeDef s=HAL_ADC_Start_DMA(adc,(uint32_t *)(uintptr_t)&dma[0][0],2u*PANEL_N);
    if(s!=HAL_OK) failed=1;
    return s;
}
void CM_ScanISR(ADC_HandleTypeDef *adc, unsigned half) {
    if(adc!=source || failed || half>1) return;
    /* If the DMA already moved back into this half, do not trust the scan. */
    uint16_t high=0;
    for(unsigned i=0;i<PANEL_N;i++) {
        uint16_t x=dma[half][i];
        latest[i]=x;
        if((uint32_t)x*PANEL_VREF_MV > 2500u*4095u) high|=(uint16_t)(1u<<i);
    }
    DO_TripISR(high);
    stamp=HAL_GetTick(); ++sequence; seen=1;
}
void CM_ErrorISR(ADC_HandleTypeDef *adc) {
    if(adc!=source) return;
    failed=1;
    DO_Task(0);
}
uint8_t CM_Healthy(uint32_t now) {
    uint32_t p=Panel_Lock();
    now=HAL_GetTick();
    uint8_t ok=(uint8_t)(seen && !failed && (uint32_t)(now-stamp)<PANEL_ADC_STALE_MS);
    Panel_Unlock(p);
    return ok;
}
void CM_Task(void) {
    uint32_t p=Panel_Lock();
    if(!seen || sequence==used || failed) { Panel_Unlock(p); return; }
    used=sequence;
    for(unsigned i=0;i<PANEL_N;i++) raw[i]=latest[i];
    Panel_Unlock(p);
    for(unsigned i=0;i<PANEL_N;i++) hist[pos][i]=raw[i];
    pos=(pos+1u)%7u;
    if(count<7) ++count;
    for(unsigned i=0;i<PANEL_N;i++) {
        uint32_t sum=0, lo=4095, hi=0;
        for(unsigned j=0;j<count;j++) {
            uint32_t x=hist[j][i]; sum+=x;
            if(x<lo) lo=x;
            if(x>hi) hi=x;
        }
        unsigned n=count;
        if(n>=3) { sum-=lo+hi; n-=2; }
        filtered[i]=(uint16_t)((sum*PANEL_VREF_MV*10u)/(4095u*n));
    }
}
const uint16_t *CM_Raw(void) { return raw; }
const uint16_t *CM_Filtered_uA(void) { return filtered; }
