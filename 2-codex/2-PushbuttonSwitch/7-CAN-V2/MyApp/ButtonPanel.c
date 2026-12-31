#include "ButtonPanel.h"
#include "CurrentMeasurement.h"
#include "DigitalInput.h"
#include "DigitalOutput.h"
#include "PanelCAN.h"
#include "STM32PrintfUART.h"
static CAN_HandleTypeDef *a,*b;
static uint32_t io_tick,di_tick,log_tick,command_tick;
static uint8_t mode_value,ready,started,has_command,adc_started;
static void command(uint32_t commands,uint32_t stamp) {
    DO_Command(commands); command_tick=stamp; has_command=1;
}
void Panel_Init(ADC_HandleTypeDef *adc,CAN_HandleTypeDef *can1,CAN_HandleTypeDef *can2) {
    DO_Init(); a=can1; b=can2;
    /* Read MODE only at startup. An unstable input leaves CAN disabled. */
    mode_value=(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)==GPIO_PIN_SET);
    uint8_t stable=1u;
    for(unsigned i=1u;i<8u;i++) {
        HAL_Delay(1u);
        uint8_t v=(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)==GPIO_PIN_SET);
        if(v!=mode_value) stable=0u;
    }
    adc_started=(CM_Start(adc)==HAL_OK);
    started=stable;
    if(started) ready=PC_Start(a,b,mode_value,command);
    io_tick=di_tick=log_tick=HAL_GetTick();
}
void Panel_Task(void) {
    uint32_t now=HAL_GetTick();
    if(now-di_tick>=5u) { di_tick=now; DI_Sample(); }
    if(now-io_tick>=1u) {
        io_tick=now;
        if(ready) PC_RxTask();
        uint32_t p=Panel_Lock(); /* ADC error cannot race an output re-enable. */
        uint32_t t=HAL_GetTick();
        DO_Task(ready && adc_started && CM_Healthy(t) && has_command && t-command_tick<PANEL_LEASE_MS);
        Panel_Unlock(p);
        CM_Task();
    }
    if(ready) PC_TxTask();
    UART_TX_Task();
#if PANEL_LOG
    if(now-log_tick>=500u) {
        log_tick=now;
        printf("MODE=%u stable=%u CAN=%u ADC=%u DI=%04X DO=%04X L=%04X\r\n",
          (unsigned)mode_value,(unsigned)started,(unsigned)ready,(unsigned)CM_Healthy(now),
          (unsigned)DI_Pressed(),(unsigned)DO_Actual(),(unsigned)DO_Latched());
        const uint16_t *raw=CM_Raw(), *ua=CM_Filtered_uA();
        printf("ADC/uA:");
        for(unsigned i=0;i<PANEL_N;i++) printf(" %u/%u",(unsigned)raw[i],(unsigned)ua[i]);
        printf("\r\n");
        for(unsigned i=0;i<2;i++) {
            PC_Stats s=PC_GetStats(i);
            printf("C%u rx=%lu bad=%lu drop=%lu pair=%lu tx=%lu fail=%lu err=%lu\r\n",i+1,
              (unsigned long)s.rx,(unsigned long)s.invalid,(unsigned long)s.drop,(unsigned long)s.pairs,
              (unsigned long)s.tx,(unsigned long)s.fail,(unsigned long)s.errors);
        }
    }
#endif
}
