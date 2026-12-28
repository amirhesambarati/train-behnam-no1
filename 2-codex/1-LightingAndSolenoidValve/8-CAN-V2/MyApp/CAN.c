#include "CAN.h"
#include "DigitalOutput.h"
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Internal state                                                      */
/* ------------------------------------------------------------------ */

static CAN_HandleTypeDef *s_port[2];          /* CAN1, CAN2 */
static uint16_t s_rx_id[CAN_PROTO_FRAME_COUNT];
static uint16_t s_tx_id[CAN_PROTO_FRAME_COUNT];
static uint8_t  s_ready;

/* Written by the RX interrupt, consumed by CanProto_Task().
 * Index 0 = CAN1, index 1 = CAN2. */
static volatile uint8_t  s_isr_mask[2][CAN_PROTO_FRAME_COUNT];
static volatile uint8_t  s_isr_pending[2];    /* bit f = frame f received */

/* Per-port status transmission state: a port only answers commands it
 * received itself, CAN_PROTO_TX_DELAY_MS after reception. */
static uint8_t  s_tx_active[2];
static uint8_t  s_tx_frame[2];
static uint32_t s_tx_due_ms[2];

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

static uint8_t read_mode_pin(void)
{
    /* Small debounce: the pin must be stable for a few consecutive reads. */
    uint8_t last = (HAL_GPIO_ReadPin(mode_GPIO_Port, mode_Pin) == GPIO_PIN_SET)
                   ? 1U : 0U;
    uint8_t stable = 0U;

    while (stable < 8U)
    {
        const uint8_t now = (HAL_GPIO_ReadPin(mode_GPIO_Port, mode_Pin) ==
                             GPIO_PIN_SET) ? 1U : 0U;
        if (now != last)
        {
            last = now;
            stable = 0U;
        }
        else
        {
            ++stable;
        }
    }
    return last;
}

/* Accept the two RX IDs of one frame pair in one bank. */
static HAL_StatusTypeDef configure_rx(CAN_HandleTypeDef *hcan, uint32_t bank,
                                      uint16_t id_base)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = bank;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint16_t)(id_base << 5);
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = (uint16_t)(0x7FEU << 5); /* ignore bit 0 */
    filter.FilterMaskIdLow = 0U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14U;
    return HAL_CAN_ConfigFilter(hcan, &filter);
}

/* Schedule the two status frames on one port for the given due tick. */
static void schedule_tx(uint8_t port, uint32_t due_ms)
{
    s_tx_active[port] = 1U;
    s_tx_frame[port] = 0U;
    s_tx_due_ms[port] = due_ms;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

CanProto_Status CanProto_Init(CAN_HandleTypeDef *hcan1, CAN_HandleTypeDef *hcan2)
{
    uint8_t i;
    uint16_t rx_base, tx_base;

    if (hcan1 == NULL || hcan2 == NULL ||
        hcan1->Instance != CAN1 || hcan2->Instance != CAN2)
        return CAN_PROTO_BAD_ARG;
    if (s_ready)
        return CAN_PROTO_BAD_ARG;

    if (read_mode_pin() != 0U)
    {
        rx_base = CAN_PROTO_RX_ID_BASE_HIGH;
        tx_base = CAN_PROTO_TX_ID_BASE_HIGH;
    }
    else
    {
        rx_base = CAN_PROTO_RX_ID_BASE_LOW;
        tx_base = CAN_PROTO_TX_ID_BASE_LOW;
    }

    for (i = 0U; i < CAN_PROTO_FRAME_COUNT; ++i)
    {
        s_rx_id[i] = (uint16_t)(rx_base + i);
        s_tx_id[i] = (uint16_t)(tx_base + i);
    }

    if (configure_rx(hcan1, 0U, rx_base) != HAL_OK ||
        configure_rx(hcan2, 14U, rx_base) != HAL_OK)
        return CAN_PROTO_HAL_ERROR;

    if (HAL_CAN_Start(hcan1) != HAL_OK)
        return CAN_PROTO_HAL_ERROR;
    if (HAL_CAN_Start(hcan2) != HAL_OK)
    {
        (void)HAL_CAN_Stop(hcan1);
        return CAN_PROTO_HAL_ERROR;
    }

    s_port[0] = hcan1;
    s_port[1] = hcan2;

    if (HAL_CAN_ActivateNotification(hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK ||
        HAL_CAN_ActivateNotification(hcan2,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK)
        return CAN_PROTO_HAL_ERROR;

    s_ready = 1U;
    return CAN_PROTO_OK;
}

uint8_t CanProto_IsLatched(uint8_t number)
{
    return DigitalOutput_IsLatched(number);
}

/* Forward one received command byte to the output module.
 * ON is honoured by DigitalOutput_Task() unless the channel is latched;
 * OFF clears the latch. */
static void apply_frame(uint8_t frame, uint8_t mask)
{
    uint8_t ch;

    for (ch = 0U; ch < CAN_PROTO_BYTES_PER_FRAME; ++ch)
    {
        const uint8_t number = (uint8_t)(frame * CAN_PROTO_BYTES_PER_FRAME + ch + 1U);

        DigitalOutput_SetCommand(number, ((mask & (1U << ch)) != 0U) ? 1U : 0U);
    }
}

/* Encode the status of six channels: 1 = OK, 0 = short circuit (latched). */
static void build_status(uint8_t frame, uint8_t data[CAN_PROTO_DLC])
{
    uint8_t ch;

    for (ch = 0U; ch < CAN_PROTO_BYTES_PER_FRAME; ++ch)
    {
        const uint8_t number = (uint8_t)(frame * CAN_PROTO_BYTES_PER_FRAME + ch + 1U);

        data[ch] = DigitalOutput_IsLatched(number)
                   ? CAN_PROTO_STATUS_SHORT
                   : CAN_PROTO_STATUS_OK;
    }
    data[CAN_PROTO_BYTES_PER_FRAME] = frame;
}

void CanProto_Task(void)
{
    uint8_t pending[2];
    uint8_t masks[2][CAN_PROTO_FRAME_COUNT];
    uint8_t port, f, frame;
    uint32_t now;

    if (!s_ready)
        return;

    now = HAL_GetTick();

    /* Snapshot the interrupt-written command masks atomically. */
    __disable_irq();
    pending[0] = s_isr_pending[0];
    pending[1] = s_isr_pending[1];
    masks[0][0] = s_isr_mask[0][0];
    masks[0][1] = s_isr_mask[0][1];
    masks[1][0] = s_isr_mask[1][0];
    masks[1][1] = s_isr_mask[1][1];
    s_isr_pending[0] = 0U;
    s_isr_pending[1] = 0U;
    __enable_irq();

    for (port = 0U; port < 2U; ++port)
    {
        if (pending[port] == 0U)
            continue;

        for (f = 0U; f < CAN_PROTO_FRAME_COUNT; ++f)
        {
            if ((pending[port] & (1U << f)) == 0U)
                continue;
            apply_frame(f, (uint8_t)(masks[port][f] & 0x3FU));
        }

        /* Answer on the same port, CAN_PROTO_TX_DELAY_MS later. */
        schedule_tx(port, now + CAN_PROTO_TX_DELAY_MS);
    }

    /* Non-blocking delayed status transmission, one frame per port per call. */
    for (port = 0U; port < 2U; ++port)
    {
        CAN_TxHeaderTypeDef header;
        uint32_t mailbox;
        uint8_t data[CAN_PROTO_DLC];

        if (!s_tx_active[port])
            continue;
        if ((int32_t)(now - s_tx_due_ms[port]) < 0)
            continue;
        if (HAL_CAN_GetTxMailboxesFreeLevel(s_port[port]) == 0U)
            continue;

        frame = s_tx_frame[port];
        build_status(frame, data);

        header.StdId = s_tx_id[frame];
        header.ExtId = 0U;
        header.IDE = CAN_ID_STD;
        header.RTR = CAN_RTR_DATA;
        header.DLC = CAN_PROTO_DLC;
        header.TransmitGlobalTime = DISABLE;

        if (HAL_CAN_AddTxMessage(s_port[port], &header, data, &mailbox) != HAL_OK)
            continue;

        if (++s_tx_frame[port] >= CAN_PROTO_FRAME_COUNT)
            s_tx_active[port] = 0U;
    }
}

/* ------------------------------------------------------------------ */
/* RX interrupt                                                        */
/* ------------------------------------------------------------------ */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t port;

    if (!s_ready)
        return;

    if (hcan->Instance == s_port[0]->Instance)
        port = 0U;
    else if (hcan->Instance == s_port[1]->Instance)
        port = 1U;
    else
        return;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        uint8_t frame;

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
            return;
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
            header.DLC != CAN_PROTO_DLC)
            continue;

        if (header.StdId == s_rx_id[0])
            frame = 0U;
        else if (header.StdId == s_rx_id[1])
            frame = 1U;
        else
            continue;

        if (data[CAN_PROTO_BYTES_PER_FRAME] != frame)
            continue;

        s_isr_mask[port][frame] = 0U;
        {
            uint8_t ch;
            for (ch = 0U; ch < CAN_PROTO_BYTES_PER_FRAME; ++ch)
            {
                if (data[ch] != 0U)
                    s_isr_mask[port][frame] |= (uint8_t)(1U << ch);
            }
        }
        s_isr_pending[port] |= (uint8_t)(1U << frame);
    }
}
