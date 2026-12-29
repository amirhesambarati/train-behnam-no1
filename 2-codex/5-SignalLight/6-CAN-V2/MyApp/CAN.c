#include "CAN.h"
#include "CurrentMonitor.h"
#include "DigitalOutput.h"
#if DEBUG_UART_LOG
#include <stdio.h>
#endif

#define RX_BASE 0x140U
#define TX_BASE 0x240U
#define FRAMES 3U
#define ALL_RX_FRAMES ((1U << FRAMES) - 1U)
#define CHANNELS_PER_FRAME 6U
#define CAN_PROTO_FRAME_DLC 7U
#define TX_DELAY 10U
#define TX_MAX_AGE 50U
#define DEPTH 32U
#define NEXT(x) (((x) + 1U) % DEPTH)

typedef struct { uint32_t tick; uint8_t port, frame, command[CHANNELS_PER_FRAME]; } Rx;
typedef struct { uint32_t tick; uint8_t frame; } Reply;
static CAN_HandleTypeDef *ports[2];
static Rx queue[DEPTH];
static volatile uint8_t rx_head, rx_tail;
/* Each bus assembles its own set; duplicate IDs do not complete a set. */
static uint8_t rx_seen[2];
static struct { Reply items[DEPTH]; uint8_t head, tail; } tx[2];
volatile uint32_t CanProto_RxDropped[2], CanProto_TxDropped[2], CanProto_LastError[2];

#if DEBUG_UART_LOG
/* All producers and the consumer run in the main loop. */
#define LOG_DEPTH 32U
static struct {
    uint32_t tick;
    uint16_t id;
    uint8_t port, tx, data[CAN_PROTO_FRAME_DLC];
} debug_frames[LOG_DEPTH];
static uint8_t debug_head, debug_tail;
static uint32_t debug_lost;

static void debug_push(uint32_t tick, uint8_t port, uint8_t outgoing,
                       uint16_t id, const uint8_t *data, uint8_t frame)
{
    const uint8_t next = (debug_head + 1U) % LOG_DEPTH;
    if (next == debug_tail) { ++debug_lost; return; }
    debug_frames[debug_head].tick = tick;
    debug_frames[debug_head].id = id;
    debug_frames[debug_head].port = port;
    debug_frames[debug_head].tx = outgoing;
    for (uint8_t i = 0U; i < CHANNELS_PER_FRAME; ++i)
        debug_frames[debug_head].data[i] = data[i];
    debug_frames[debug_head].data[6] = frame;
    debug_head = next;
}
#endif

void CanProto_DebugTask(void)
{
#if DEBUG_UART_LOG
    static uint32_t last;
    const uint32_t now = HAL_GetTick();
    if (now - last < 10U) return;
    if (debug_tail != debug_head) {
        const uint8_t i = debug_tail;
        const uint8_t *d = debug_frames[i].data;
        printf("%lu CAN%u %s %03X DLC=7 %02X %02X %02X %02X %02X %02X %02X\r\n",
               (unsigned long)debug_frames[i].tick, (unsigned)debug_frames[i].port + 1U,
               debug_frames[i].tx ? "TXQ" : "RX", (unsigned)debug_frames[i].id,
               (unsigned)d[0], (unsigned)d[1], (unsigned)d[2], (unsigned)d[3],
               (unsigned)d[4], (unsigned)d[5], (unsigned)d[6]);
        debug_tail = (i + 1U) % LOG_DEPTH;
        last = now;
    } else if (debug_lost) {
        printf("CAN log dropped=%lu\r\n", (unsigned long)debug_lost);
        debug_lost = 0U;
        last = now;
    }
#endif
}

static HAL_StatusTypeDef filter(CAN_HandleTypeDef *can, uint8_t bank, uint16_t id, uint16_t mask)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = bank;
    f.SlaveStartFilterBank = 14U;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterIdHigh = id << 5;
    f.FilterMaskIdHigh = mask << 5;
    f.FilterMaskIdLow = 0x0006U; /* IDE + RTR must both be zero */
    f.FilterActivation = ENABLE;
    return HAL_CAN_ConfigFilter(can, &f);
}

HAL_StatusTypeDef CanProto_Init(CAN_HandleTypeDef *first, CAN_HandleTypeDef *second)
{
    if (!first || !second || first->Instance != CAN1 || second->Instance != CAN2) return HAL_ERROR;
    ports[0] = first;
    ports[1] = second;
    for (uint8_t p = 0; p < 2U; ++p) {
        const uint8_t bank = 14U * p;
        if (filter(ports[p], bank, RX_BASE, 0x7FEU) != HAL_OK ||
            filter(ports[p], bank + 1U, RX_BASE + 2U, 0x7FFU) != HAL_OK) return HAL_ERROR;
    }
    for (uint8_t p = 0; p < 2U; ++p)
        if (HAL_CAN_Start(ports[p]) != HAL_OK || HAL_CAN_ActivateNotification(ports[p],
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK) return HAL_ERROR;
    return HAL_OK;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    if (can != ports[0] && can != ports[1]) return;
    const uint8_t p = (can == ports[1]);
    /* Bound IRQ work, including when the FIFO is replenished during ISR. */
    for (uint8_t n = 0; n < 3U && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0); ++n) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC != CAN_PROTO_FRAME_DLC ||
            header.StdId < RX_BASE || header.StdId >= RX_BASE + FRAMES ||
            data[6] != header.StdId - RX_BASE) continue;
        uint8_t i = 0U;
        for (; i < CHANNELS_PER_FRAME; ++i) if (data[i] > OUT_ON) break;
        if (i != CHANNELS_PER_FRAME) continue;
        const uint32_t key = __get_PRIMASK();
        __disable_irq();
        const uint8_t next = NEXT(rx_head);
        if (next == rx_tail) ++CanProto_RxDropped[p];
        else {
            Rx *r = &queue[rx_head];
            r->tick = HAL_GetTick();
            r->frame = data[6];
            r->port = p;
            for (i = 0U; i < CHANNELS_PER_FRAME; ++i) r->command[i] = data[i];
            rx_head = next;
        }
        __set_PRIMASK(key);
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *can)
{
    if (can == ports[0] || can == ports[1]) {
        const uint8_t p = (can == ports[1]);
        CanProto_LastError[p] = HAL_CAN_GetError(can);
    }
}

static uint8_t pop(Rx *r)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint8_t available = rx_head != rx_tail;
    if (available) {
        *r = queue[rx_tail];
        rx_tail = NEXT(rx_tail);
    }
    __set_PRIMASK(key);
    return available;
}

void CanProto_Task(void)
{
    Rx r;
    /* Limit work between successive protection checks. */
    for (uint8_t n = 0; n < 4U && pop(&r); ++n) {
        const uint32_t now = HAL_GetTick();
#if DEBUG_UART_LOG
        debug_push(r.tick, r.port, 0U, RX_BASE + r.frame, r.command, r.frame);
#endif
        for (uint8_t i = 0; i < CHANNELS_PER_FRAME; ++i)
            DigitalOutput_SetCommand(r.frame * CHANNELS_PER_FRAME + i + 1U,
                                     (OutputCommand)r.command[i], now);
        const uint8_t p = r.port;
        rx_seen[p] |= (uint8_t)(1U << r.frame);
        if (rx_seen[p] != ALL_RX_FRAMES) continue;
        rx_seen[p] = 0U;

        const uint8_t next = NEXT(tx[p].head);
        if (next == tx[p].tail) ++CanProto_TxDropped[p];
        else {
            /* r.tick is the reception time of the frame that completed the set. */
            tx[p].items[tx[p].head] = (Reply){ r.tick, 0U };
            tx[p].head = next;
        }
    }
    for (uint8_t p = 0; p < 2U; ++p) {
        if (tx[p].head == tx[p].tail) continue;
        Reply *reply = &tx[p].items[tx[p].tail];
        const uint32_t age = HAL_GetTick() - reply->tick;
        if (age >= TX_MAX_AGE) {
            ++CanProto_TxDropped[p];
            tx[p].tail = NEXT(tx[p].tail);
            continue;
        }
        if (age < TX_DELAY) continue;
        while (reply->frame < FRAMES && HAL_CAN_GetTxMailboxesFreeLevel(ports[p])) {
            CAN_TxHeaderTypeDef header = {0};
            uint32_t mailbox;
            uint8_t data[8] = {0};
            header.StdId = TX_BASE + reply->frame;
            header.IDE = CAN_ID_STD;
            header.RTR = CAN_RTR_DATA;
            header.DLC = CAN_PROTO_FRAME_DLC;
            header.TransmitGlobalTime = DISABLE;
            for (uint8_t i = 0; i < CHANNELS_PER_FRAME; ++i)
                data[i] = CurrentMonitor_Status(reply->frame * CHANNELS_PER_FRAME + i + 1U);
            data[6] = reply->frame;
            if (HAL_CAN_AddTxMessage(ports[p], &header, data, &mailbox) != HAL_OK) break;
#if DEBUG_UART_LOG
            debug_push(HAL_GetTick(), p, 1U, (uint16_t)header.StdId, data, data[6]);
#endif
            ++reply->frame;
        }
        if (reply->frame == FRAMES) tx[p].tail = NEXT(tx[p].tail);
    }
}
