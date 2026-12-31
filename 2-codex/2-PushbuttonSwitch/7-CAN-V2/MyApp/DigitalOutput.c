#include "DigitalOutput.h"
typedef struct { GPIO_TypeDef *port; uint16_t pin; } Pin;
static const Pin pins[PANEL_N]={
 {GPIOA,GPIO_PIN_8},{GPIOC,GPIO_PIN_9},{GPIOC,GPIO_PIN_8},{GPIOC,GPIO_PIN_7},
 {GPIOC,GPIO_PIN_6},{GPIOD,GPIO_PIN_15},{GPIOD,GPIO_PIN_14},{GPIOD,GPIO_PIN_13},
 {GPIOD,GPIO_PIN_12},{GPIOD,GPIO_PIN_11},{GPIOD,GPIO_PIN_10},{GPIOD,GPIO_PIN_9},
 {GPIOD,GPIO_PIN_8},{GPIOB,GPIO_PIN_15}};
static volatile uint16_t actual, latch, raw_high;
static uint32_t commands, blink_start[PANEL_N];
static uint16_t enabled;
#define BLINK_STEP_MS 500u
static void write_pin(unsigned i, unsigned on) {
    HAL_GPIO_WritePin(pins[i].port,pins[i].pin,on==PANEL_ACTIVE_HIGH?GPIO_PIN_SET:GPIO_PIN_RESET);
}
void DO_Init(void) {
    commands=0; enabled=0; actual=0; latch=0; raw_high=0;
    for(unsigned i=0;i<PANEL_N;i++) write_pin(i,0);
}
void DO_Command(uint32_t next_commands) {
    uint32_t now=HAL_GetTick(), p=Panel_Lock();
    enabled=0;
    for(unsigned i=0;i<PANEL_N;i++) {
        unsigned shift=2u*i;
        unsigned state=(next_commands>>shift)&3u;
        if(state!=0u) enabled|=(uint16_t)(1u<<i);
        if(state==1u && ((commands>>shift)&3u)!=1u) blink_start[i]=now;
    }
    commands=next_commands;
    latch &= enabled; /* Only an explicit zero in a valid command clears a latch. */
    Panel_Unlock(p);
}
void DO_Task(uint8_t permit) {
    uint32_t now=HAL_GetTick();
    uint16_t requested=0;
    if(permit) {
        for(unsigned i=0;i<PANEL_N;i++) {
            unsigned state=(commands>>(2u*i))&3u;
            if(state==2u || (state==1u && (((now-blink_start[i])/BLINK_STEP_MS)&1u)==0u))
                requested|=(uint16_t)(1u<<i);
        }
    }
    uint32_t p=Panel_Lock();
    if(permit) latch |= enabled & raw_high;
    uint16_t next=(uint16_t)(requested & ~latch);
    uint16_t changed=next^actual;
    for(unsigned i=0;i<PANEL_N;i++) if(changed&(1u<<i)) write_pin(i,(next>>i)&1u);
    actual=next;
    Panel_Unlock(p);
}
void DO_TripISR(uint16_t high) {
    uint32_t p=Panel_Lock();
    raw_high=high;
    uint16_t trip=actual&high;
    for(unsigned i=0;i<PANEL_N;i++) if(trip&(1u<<i)) write_pin(i,0);
    actual &= (uint16_t)~trip;
    latch |= trip;
    Panel_Unlock(p);
}
uint16_t DO_Latched(void) { return latch; }
uint16_t DO_Actual(void) { return actual; }
