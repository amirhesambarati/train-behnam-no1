#include "uart.h"

#if BOARD_UART_DEBUG
#include <string.h>
#include "digital_out.h"
#define UQ 32u
/* 8-digit tick, " ADC", up to 6 chars per uint16_t, and CRLF. */
#define LINE_MAX (14u + 6u * DIGITAL_OUT_COUNT)
static UART_HandleTypeDef *port;
static uint8_t queue[UQ][LINE_MAX], len[UQ], out[LINE_MAX];
static uint8_t head, tail;
static volatile uint8_t busy;
static uint32_t dropped;
static void hex(uint8_t **p, uint32_t v, unsigned n)
{
    static const char digits[] = "0123456789ABCDEF";
    while (n != 0u) { --n; *(*p)++ = (uint8_t)digits[(v >> (4u*n)) & 15u]; }
}
void BoardUart_Init(UART_HandleTypeDef *h)
{
    port = h; head = tail = busy = 0u; dropped = 0u;
}
void BoardUart_CanFrame(unsigned bus, uint8_t tx, uint16_t id,
                       uint8_t n, const uint8_t *data, uint32_t tick)
{
    uint8_t *p;
    unsigned i;
    const uint8_t next = (head + 1u) % UQ;
    if (port == NULL) return;
    if (next == tail) { ++dropped; return; }
    if (n > 8u) n = 8u;
    p = queue[head];
    hex(&p, tick, 8u); *p++=' ';
    *p++='C'; *p++='A'; *p++='N'; *p++=(uint8_t)('0'+bus); *p++=' ';
    *p++=tx?'T':'R'; *p++='X'; *p++=' ';
    hex(&p,id,3u); *p++=' '; hex(&p,n,1u);
    for (i=0; i<n; ++i) { *p++=' '; hex(&p,data[i],2u); }
    *p++='\r'; *p++='\n';
    len[head] = (uint8_t)(p - queue[head]); head = next;
}
void BoardUart_AdcSamples(const uint16_t *values, uint32_t tick)
{
    uint8_t *p;
    unsigned i, n;
    uint16_t v;
    uint8_t digits[5];
    const uint8_t next = (head + 1u) % UQ;
    if (port == NULL) return;
    if (next == tail) { ++dropped; return; }
    p = queue[head];
    hex(&p, tick, 8u); *p++ = ' ';
    *p++ = 'A'; *p++ = 'D'; *p++ = 'C';
    for (i = 0u; i < DIGITAL_OUT_COUNT; ++i) {
        *p++ = ' ';
        v = values[i]; n = 0u;
        do {
            digits[n++] = (uint8_t)('0' + v % 10u);
            v /= 10u;
        } while (v != 0u);
        while (n != 0u) *p++ = digits[--n];
    }
    *p++ = '\r'; *p++ = '\n';
    len[head] = (uint8_t)(p - queue[head]); head = next;
}
void BoardUart_Service(void)
{
    HAL_StatusTypeDef result;
    if (port == NULL || busy || head == tail) return;
    memcpy(out, queue[tail], len[tail]);
    busy = 1u;
    result = HAL_UART_Transmit_IT(port, out, len[tail]);
    if (result != HAL_OK) busy = 0u;
    if (result != HAL_BUSY) {
        if (result != HAL_OK) ++dropped;
        tail = (tail + 1u) % UQ;
    }
}
uint32_t BoardUart_Dropped(void) { return dropped; }
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h) { if (h == port) busy = 0u; }
#else
void BoardUart_Init(UART_HandleTypeDef *h) { (void)h; }
void BoardUart_Service(void) { }
void BoardUart_CanFrame(unsigned bus, uint8_t tx, uint16_t id,
                       uint8_t n, const uint8_t *data, uint32_t tick)
{ (void)bus; (void)tx; (void)id; (void)n; (void)data; (void)tick; }
void BoardUart_AdcSamples(const uint16_t *values, uint32_t tick)
{ (void)values; (void)tick; }
uint32_t BoardUart_Dropped(void) { return 0u; }
#endif
