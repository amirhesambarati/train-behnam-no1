/* Adapted from the supplied library. printf/Log and TX task: main context only. */
#include "STM32PrintfUART.h"
extern UART_HandleTypeDef huart1;
static uint8_t queue[1024], dma_buf[256];
static unsigned head,tail;
static volatile uint8_t busy;
static void put(uint8_t c) {
    unsigned next=(head+1u)%sizeof(queue);
    if(next!=tail) { queue[head]=c; head=next; }
}
void Log(const char *log) { while(*log) put((uint8_t)*log++); }
#if defined(__ARMCC_VERSION)
int fputc(int ch,FILE *f) { (void)f; put((uint8_t)ch); return ch; }
#elif defined(__GNUC__)
int _write(int file,char *ptr,int len) {
    (void)file; for(int i=0;i<len;i++) put((uint8_t)ptr[i]); return len;
}
#endif
unsigned UART_TX_Free(void) { return (tail+sizeof(queue)-head-1u)%sizeof(queue); }
void UART_TX_Task(void) {
    if(busy || head==tail) return;
    unsigned next=tail,count=0;
    while(next!=head && count<sizeof(dma_buf)) {
        dma_buf[count++]=queue[next]; next=(next+1u)%sizeof(queue);
    }
    busy=1;
    if(HAL_UART_Transmit_DMA(&huart1,dma_buf,(uint16_t)count)==HAL_OK) tail=next;
    else busy=0;
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) { if(h==&huart1) busy=0; }
