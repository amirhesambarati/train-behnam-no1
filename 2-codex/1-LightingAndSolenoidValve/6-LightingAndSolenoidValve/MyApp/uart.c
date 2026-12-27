/**
 * @file    uart.c
 * @brief   Non-blocking debug UART (USART1, 115200 8N1) with ring buffer.
 */
#include "uart.h"
#include "current_sense.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

#define UART_RING_SIZE   2048U
#define UART_LINE_MAX    256U

static uint8_t          s_ring[UART_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
static volatile uint16_t s_tx_len;
static volatile uint8_t  s_tx_busy;
static uint32_t          s_last_log_tick;

/* --------------------------------------------------------------------------
 * Ring buffer
 * ------------------------------------------------------------------------ */
static void uart_ring_push(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();

    for (i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((s_head + 1U) % UART_RING_SIZE);
        if (next == s_tail)
        {
            break; /* buffer full: drop remaining bytes, never block */
        }
        s_ring[s_head] = data[i];
        s_head = next;
    }

    __set_PRIMASK(primask);
}

void uart_write_string(const char *str)
{
    if (str != NULL)
    {
        uart_ring_push((const uint8_t *)str, (uint16_t)strlen(str));
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------ */
void uart_init(void)
{
    s_head = 0U;
    s_tail = 0U;
    s_tx_len = 0U;
    s_tx_busy = 0U;
    s_last_log_tick = HAL_GetTick();
}

void uart_task(void)
{
    /* 1) Push pending bytes to USART1 via interrupt-driven transmit. */
    if ((s_tx_busy == 0U) && (s_head != s_tail))
    {
        uint16_t chunk;
        if (s_head > s_tail)
        {
            chunk = (uint16_t)(s_head - s_tail);
        }
        else
        {
            chunk = (uint16_t)(UART_RING_SIZE - s_tail);
        }

        s_tx_len  = chunk;
        s_tx_busy = 1U;

        if (HAL_UART_Transmit_IT(&huart1, &s_ring[s_tail], chunk) != HAL_OK)
        {
            s_tx_busy = 0U;
            s_tx_len  = 0U;
        }
    }

    /* 2) Every 5 seconds, log the 12 ADC samples. */
    if ((HAL_GetTick() - s_last_log_tick) >= UART_LOG_PERIOD_MS)
    {
        char line[UART_LINE_MAX];
        int n;
        uint32_t i;
        const uint16_t *samples = current_sense_get_samples();

        s_last_log_tick = HAL_GetTick();

        n = snprintf(line, sizeof(line), "[ADC] samples:");
        for (i = 0U; (i < CURRENT_SENSE_COUNT) && (n > 0) && ((uint32_t)n < sizeof(line)); i++)
        {
            n += snprintf(line + n, sizeof(line) - (uint32_t)n,
                          " %u", (unsigned int)samples[i]);
        }
        if ((n > 0) && ((uint32_t)n < (sizeof(line) - 2U)))
        {
            line[n++] = '\r';
            line[n++] = '\n';
            line[n]   = '\0';
            uart_ring_push((const uint8_t *)line, (uint16_t)n);
        }
    }
}

void uart_send_can_event(can_bus_t bus,
                         can_dir_t dir,
                         uint32_t id,
                         const uint8_t *data,
                         uint8_t len)
{
    char line[UART_LINE_MAX];
    int n;
    uint32_t i;
    const char *bus_name = (bus == CAN_BUS_1) ? "CAN1" : "CAN2";
    const char *dir_name = (dir == CAN_DIR_RX) ? "RX" : "TX";

    n = snprintf(line, sizeof(line), "[%s %s] ID=0x%03lX DLC=%u DATA=",
                 bus_name, dir_name, (unsigned long)id, (unsigned int)len);

    for (i = 0U; (i < len) && (n > 0) && ((uint32_t)n < sizeof(line)); i++)
    {
        n += snprintf(line + n, sizeof(line) - (uint32_t)n,
                      "%02X%s", (unsigned int)data[i],
                      (i + 1U < len) ? " " : "");
    }

    if ((n > 0) && ((uint32_t)n < (sizeof(line) - 2U)))
    {
        line[n++] = '\r';
        line[n++] = '\n';
        line[n]   = '\0';
        uart_ring_push((const uint8_t *)line, (uint16_t)n);
    }
}

/* --------------------------------------------------------------------------
 * HAL UART callbacks (interrupt context)
 * ------------------------------------------------------------------------ */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        s_tail = (uint16_t)((s_tail + s_tx_len) % UART_RING_SIZE);
        s_tx_busy = 0U;
        s_tx_len  = 0U;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        /* Recover from UART error without blocking. */
        s_tx_busy = 0U;
        s_tx_len  = 0U;
    }
}
