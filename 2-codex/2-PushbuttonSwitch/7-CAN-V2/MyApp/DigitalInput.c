#include "DigitalInput.h"
static const uint8_t epins[12]={1,2,3,4,5,6,10,11,12,13,14,15};
static uint8_t run[PANEL_N], remaining[PANEL_N];
static uint32_t epoch[PANEL_N];
static uint16_t pressed;
void DI_Sample(void) {
    uint32_t e=GPIOE->IDR, b=GPIOB->IDR;
    for(unsigned i=0;i<PANEL_N;i++) {
        unsigned high=i<12 ? (e>>epins[i])&1u : (b>>(10u+i-12u))&1u;
        uint16_t bit=(uint16_t)(1u<<i);
        if(high==((pressed>>i)&1u)) { run[i]=0; continue; }
        if(++run[i]<10) continue;
        run[i]=0;
        if(high) { pressed|=bit; remaining[i]=5; ++epoch[i]; }
        else pressed &= (uint16_t)~bit;
    }
}
uint16_t DI_Pressed(void) { return pressed; }
void DI_Build(uint8_t group, uint8_t data[8], uint32_t epochs[7]) {
    for(unsigned j=0;j<7;j++) {
        unsigned i=7u*group+j;
        data[j]=(uint8_t)(remaining[i]!=0 || ((pressed>>i)&1u));
        epochs[j]=epoch[i];
    }
    data[7]=group;
}
void DI_Confirm(uint8_t group, const uint8_t data[8], const uint32_t epochs[7]) {
    for(unsigned j=0;j<7;j++) {
        unsigned i=7u*group+j;
        if(data[j] && remaining[i] && epoch[i]==epochs[j]) --remaining[i];
    }
}
