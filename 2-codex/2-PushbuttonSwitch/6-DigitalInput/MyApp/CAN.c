#include "can.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* 252 bytes = 36 frames of seven payload bytes. */
#define CAN_LOG_MAX_TEXT 252u

static CAN_HandleTypeDef *ports[2];
static uint16_t ids[2];
static uint32_t wait_ms;

/* Standalone debug setup: one accept-all bank per bxCAN instance. */
static HAL_StatusTypeDef configure_rx(CAN_HandleTypeDef *hcan, uint32_t bank)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14u;
    return HAL_CAN_ConfigFilter(hcan, &filter);
}

CanLogStatus CanLog_Init(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2,
                         uint16_t id1, uint16_t id2, uint32_t queue_timeout_ms)
{
    if (can1 == NULL || can2 == NULL || can1->Instance != CAN1 ||
        can2->Instance != CAN2 || id1 > 0x7FFu || id2 > 0x7FFu)
        return CAN_LOG_BAD_ARG;
    if (ports[0] != NULL)
        return CAN_LOG_BAD_ARG;

    if (configure_rx(can1, 0u) != HAL_OK || configure_rx(can2, 14u) != HAL_OK)
        return CAN_LOG_HAL_ERROR;

    if (HAL_CAN_Start(can1) != HAL_OK)
        return CAN_LOG_HAL_ERROR;
    if (HAL_CAN_Start(can2) != HAL_OK) {
        (void)HAL_CAN_Stop(can1);
        return CAN_LOG_HAL_ERROR;
    }
    ids[0] = id1;
    ids[1] = id2;
    wait_ms = queue_timeout_ms;
    ports[0] = can1;
    ports[1] = can2;
    return CAN_LOG_OK;
}

void CanLog_RxTask(void)
{
    static const char hex[] = "0123456789ABCDEF";
    unsigned port;

    for (port = 0u; port < 2u; ++port) {
        CAN_HandleTypeDef *hcan = ports[port];
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        char bytes[24];
        unsigned n, i, pos = 0u;

        if (hcan == NULL || HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) == 0u)
            continue;
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            printf("CAN%u RX read error\r\n", port + 1u);
            continue;
        }

        n = (header.RTR == CAN_RTR_REMOTE) ? 0u : (unsigned)header.DLC;
        if (n > 8u) n = 8u;
        for (i = 0u; i < n; ++i) {
            if (i != 0u) bytes[pos++] = ' ';
            bytes[pos++] = hex[data[i] >> 4];
            bytes[pos++] = hex[data[i] & 0x0Fu];
        }
        bytes[pos] = '\0';
        printf("CAN%u RX %s ID=0x%lX DLC=%u %s [%s]\r\n",
               port + 1u, header.IDE == CAN_ID_EXT ? "EXT" : "STD",
               (unsigned long)(header.IDE == CAN_ID_EXT ? header.ExtId : header.StdId),
               (unsigned)header.DLC,
               header.RTR == CAN_RTR_REMOTE ? "RTR" : "DATA", bytes);
    }
}

static CanLogStatus send_log(unsigned port, const char *fmt, va_list args)
{
    char text[CAN_LOG_MAX_TEXT + 1u];
    CAN_TxHeaderTypeDef header = {0};
    CAN_HandleTypeDef *hcan = ports[port];
    uint32_t start;
    unsigned offset = 0u, seq = 0u, length;
    int n;

    if (hcan == NULL) return CAN_LOG_NOT_READY;
    if (fmt == NULL) return CAN_LOG_BAD_ARG;
    n = vsnprintf(text, sizeof text, fmt, args);
    if (n < 0) return CAN_LOG_FORMAT_ERROR;
    if ((unsigned)n > CAN_LOG_MAX_TEXT) return CAN_LOG_TOO_LONG;
    length = (unsigned)n;

    header.StdId = ids[port];
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.TransmitGlobalTime = DISABLE;
    start = HAL_GetTick();

    do {
        uint8_t frame[8] = {0};
        uint32_t mailbox;
        unsigned count = length - offset;
        if (count > 7u) count = 7u;

        /* Bit 7: first; bit 6: last; bits 5:0: zero-based frame index. */
        frame[0] = (uint8_t)(seq | (seq == 0u ? 0x80u : 0u) |
                             (offset + count == length ? 0x40u : 0u));
        memcpy(&frame[1], &text[offset], count);
        header.DLC = count + 1u;

        while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0u) {
            if ((uint32_t)(HAL_GetTick() - start) >= wait_ms)
                return CAN_LOG_TIMEOUT;
        }
        if (HAL_CAN_AddTxMessage(hcan, &header, frame, &mailbox) != HAL_OK)
            return CAN_LOG_HAL_ERROR;
        offset += count;
        ++seq;
    } while (offset < length);

    return CAN_LOG_OK;
}

CanLogStatus CanLog1(const char *fmt, ...)
{
    CanLogStatus result;
    va_list args;
    va_start(args, fmt);
    result = send_log(0u, fmt, args);
    va_end(args);
    return result;
}

CanLogStatus CanLog2(const char *fmt, ...)
{
    CanLogStatus result;
    va_list args;
    va_start(args, fmt);
    result = send_log(1u, fmt, args);
    va_end(args);
    return result;
}
