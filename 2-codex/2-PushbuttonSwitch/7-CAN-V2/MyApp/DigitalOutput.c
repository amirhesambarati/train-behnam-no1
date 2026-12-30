#include "DigitalOutput.h"
typedef struct { GPIO_TypeDef *port; uint16_t pin; } Pin;
static const Pin pins[PANEL_N]={
 {GPIOA,GPIO_PIN_8},{GPIOC,GPIO_PIN_9},{GPIOC,GPIO_PIN_8},{GPIOC,GPIO_PIN_7},
 {GPIOC,GPIO_PIN_6},{GPIOD,GPIO_PIN_15},{GPIOD,GPIO_PIN_14},{GPIOD,GPIO_PIN_13},
 {GPIOD,GPIO_PIN_12},{GPIOD,GPIO_PIN_11},{GPIOD,GPIO_PIN_10},{GPIOD,GPIO_PIN_9},
 {GPIOD,GPIO_PIN_8},{GPIOB,GPIO_PIN_15}};
static volatile uint16_t actual, latch, raw_high;
static uint16_t command;
static void write_pin(unsigned i, unsigned on) {
    HAL_GPIO_WritePin(pins[i].port,pins[i].pin,on==PANEL_ACTIVE_HIGH?GPIO_PIN_SET:GPIO_PIN_RESET);
}
void DO_Init(void) {
    command=0; actual=0; latch=0; raw_high=0;
    for(unsigned i=0;i<PANEL_N;i++) write_pin(i,0);
}
void DO_Command(uint16_t mask) {
    uint32_t p=Panel_Lock();
    command=mask&PANEL_MASK;
    latch &= command; /* Only an explicit zero in a valid command clears a latch. */
    Panel_Unlock(p);
}
void DO_Task(uint8_t permit) {
    uint32_t p=Panel_Lock();
    if(permit) latch |= command & raw_high;
    uint16_t next=permit ? (uint16_t)(command & ~latch) : 0;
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
