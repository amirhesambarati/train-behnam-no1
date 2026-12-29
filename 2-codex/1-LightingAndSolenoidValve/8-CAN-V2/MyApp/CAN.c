#include "CAN.h"
#include "DigitalOutput.h"
#include <stddef.h>

#if (CAN_PROTO_DEBUG)
#include <stdio.h>
#endif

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
/* Raw payload of the last accepted frame per port/frame, mirrored to UART. */
static volatile uint8_t  s_isr_raw[2][CAN_PROTO_FRAME_COUNT][CAN_PROTO_DLC];

/* Per-port status transmission state: a port only answers commands it
 * received itself, CAN_PROTO_TX_DELAY_MS after reception. */
static uint8_t  s_tx_active[2];
static uint8_t  s_tx_frame[2];
static uint32_t s_tx_due_ms[2];

/* ------------------------------------------------------------------ */
/* Debug instrumentation                                               */
/* Set CAN_PROTO_DEBUG to 0 in CAN.h to remove every printf.           */
/* Counters are updated inside the interrupt, printed from the task.   */
/* ------------------------------------------------------------------ */

#if (CAN_PROTO_DEBUG)
#define CAN_DBG(...)   do { printf(__VA_ARGS__); } while (0)

static volatile uint32_t s_dbg_rx_ok[2];     /* valid command frames     */
static volatile uint32_t s_dbg_rx_bad[2];    /* IDE/RTR/DLC mismatch     */
static volatile uint32_t s_dbg_rx_wrong_id[2];
static volatile uint32_t s_dbg_rx_wrong_byte[2]; /* data[6] != frame     */
static volatile uint32_t s_dbg_rx_read_err[2];
static volatile uint32_t s_dbg_rx_irq[2];    /* callback entries         */
static volatile uint32_t s_dbg_tx_ok[2];
static volatile uint32_t s_dbg_tx_busy[2];   /* no free mailbox          */
static volatile uint32_t s_dbg_tx_err[2];    /* AddTxMessage failed      */
static volatile uint32_t s_dbg_can_err[2];   /* HAL_CAN_ErrorCallback    */
static volatile uint32_t s_dbg_can_err_code[2];

/* Last frame seen by the interrupt, printed by the task. */
static volatile uint16_t s_dbg_last_id[2];
static volatile uint8_t  s_dbg_last_dlc[2];
static volatile uint8_t  s_dbg_last_data[2][8];
static uint32_t s_dbg_last_report_ms;
#else
#define CAN_DBG(...)   do { } while (0)
#endif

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
    HAL_StatusTypeDef status;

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

    status = HAL_CAN_ConfigFilter(hcan, &filter);
    CAN_DBG("CAN%u filter bank %lu id=0x%03X mask=0x%03X -> %s (%lu)\r\n",
            (unsigned)(hcan->Instance == CAN1 ? 1U : 2U), (unsigned long)bank,
            (unsigned)id_base, 0x7FEU,
            (status == HAL_OK) ? "OK" : "FAIL", (unsigned long)status);
    return status;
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
    uint8_t mode_pin_state;

    if (hcan1 == NULL || hcan2 == NULL ||
        hcan1->Instance != CAN1 || hcan2->Instance != CAN2)
    {
        CAN_DBG("CAN init: BAD_ARG (hcan1=%p hcan2=%p)\r\n",
                (void *)hcan1, (void *)hcan2);
        return CAN_PROTO_BAD_ARG;
    }
    if (s_ready)
    {
        CAN_DBG("CAN init: already started, call ignored\r\n");
        return CAN_PROTO_BAD_ARG;
    }

    mode_pin_state = read_mode_pin();
    CAN_DBG("CAN init: mode pin = %u -> %s IDs\r\n",
            (unsigned)mode_pin_state, (mode_pin_state != 0U) ? "HIGH" : "LOW");

    if (mode_pin_state != 0U)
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
    CAN_DBG("CAN init: RX 0x%03X/0x%03X  TX 0x%03X/0x%03X\r\n",
            (unsigned)s_rx_id[0], (unsigned)s_rx_id[1],
            (unsigned)s_tx_id[0], (unsigned)s_tx_id[1]);

    /* Both ports must already be initialised by CubeMX (HAL_CAN_Init). */
    CAN_DBG("CAN1 state before start: %lu, CAN2 state: %lu\r\n",
            (unsigned long)HAL_CAN_GetState(hcan1),
            (unsigned long)HAL_CAN_GetState(hcan2));

    if (configure_rx(hcan1, 0U, rx_base) != HAL_OK ||
        configure_rx(hcan2, 14U, rx_base) != HAL_OK)
        return CAN_PROTO_HAL_ERROR;

    if (HAL_CAN_Start(hcan1) != HAL_OK)
    {
        CAN_DBG("CAN1 start FAILED, error=0x%08lX state=%lu\r\n",
                (unsigned long)HAL_CAN_GetError(hcan1),
                (unsigned long)HAL_CAN_GetState(hcan1));
        return CAN_PROTO_HAL_ERROR;
    }
    CAN_DBG("CAN1 started\r\n");

    if (HAL_CAN_Start(hcan2) != HAL_OK)
    {
        CAN_DBG("CAN2 start FAILED, error=0x%08lX state=%lu\r\n",
                (unsigned long)HAL_CAN_GetError(hcan2),
                (unsigned long)HAL_CAN_GetState(hcan2));
        (void)HAL_CAN_Stop(hcan1);
        return CAN_PROTO_HAL_ERROR;
    }
    CAN_DBG("CAN2 started\r\n");

    s_port[0] = hcan1;
    s_port[1] = hcan2;

    if (HAL_CAN_ActivateNotification(hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK ||
        HAL_CAN_ActivateNotification(hcan2,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK)
    {
        CAN_DBG("CAN notification FAILED (CAN1 err=0x%08lX, CAN2 err=0x%08lX)\r\n",
                (unsigned long)HAL_CAN_GetError(hcan1),
                (unsigned long)HAL_CAN_GetError(hcan2));
        return CAN_PROTO_HAL_ERROR;
    }

    s_ready = 1U;
    CAN_DBG("CAN init: OK\r\n");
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

            CAN_DBG("CAN%u RX id=0x%03X frame=%u mask=0x%02X (CH%u..CH%u) "
                    "data=%02X %02X %02X %02X %02X %02X | %02X\r\n",
                    (unsigned)(port + 1U), (unsigned)s_rx_id[f], (unsigned)f,
                    (unsigned)(masks[port][f] & 0x3FU),
                    (unsigned)(f * CAN_PROTO_BYTES_PER_FRAME + 1U),
                    (unsigned)(f * CAN_PROTO_BYTES_PER_FRAME + CAN_PROTO_BYTES_PER_FRAME),
                    s_isr_raw[port][f][0], s_isr_raw[port][f][1],
                    s_isr_raw[port][f][2], s_isr_raw[port][f][3],
                    s_isr_raw[port][f][4], s_isr_raw[port][f][5],
                    s_isr_raw[port][f][6]);

            apply_frame(f, (uint8_t)(masks[port][f] & 0x3FU));
        }

        /* Answer on the same port, CAN_PROTO_TX_DELAY_MS later. */
        schedule_tx(port, now + CAN_PROTO_TX_DELAY_MS);
        CAN_DBG("CAN%u: status TX scheduled at %lu ms\r\n",
                (unsigned)(port + 1U), (unsigned long)(now + CAN_PROTO_TX_DELAY_MS));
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
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_tx_busy[port];
#endif
            continue;
        }

        frame = s_tx_frame[port];
        build_status(frame, data);

        header.StdId = s_tx_id[frame];
        header.ExtId = 0U;
        header.IDE = CAN_ID_STD;
        header.RTR = CAN_RTR_DATA;
        header.DLC = CAN_PROTO_DLC;
        header.TransmitGlobalTime = DISABLE;

        if (HAL_CAN_AddTxMessage(s_port[port], &header, data, &mailbox) != HAL_OK)
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_tx_err[port];
            CAN_DBG("CAN%u TX FAILED frame=%u id=0x%03X err=0x%08lX state=%lu\r\n",
                    (unsigned)(port + 1U), (unsigned)frame, (unsigned)header.StdId,
                    (unsigned long)HAL_CAN_GetError(s_port[port]),
                    (unsigned long)HAL_CAN_GetState(s_port[port]));
#endif
            continue;
        }

#if (CAN_PROTO_DEBUG)
        ++s_dbg_tx_ok[port];
        CAN_DBG("CAN%u TX id=0x%03X mb=%lu data=%02X %02X %02X %02X %02X %02X | %02X\r\n",
                (unsigned)(port + 1U), (unsigned)header.StdId, (unsigned long)mailbox,
                data[0], data[1], data[2], data[3], data[4], data[5], data[6]);
#endif

        if (++s_tx_frame[port] >= CAN_PROTO_FRAME_COUNT)
            s_tx_active[port] = 0U;
    }

#if (CAN_PROTO_DEBUG)
    /* Once per second: bus/controller health and frame counters. */
    if ((uint32_t)(now - s_dbg_last_report_ms) >= 1000U)
    {
        s_dbg_last_report_ms = now;
        for (port = 0U; port < 2U; ++port)
        {
            CAN_DBG("CAN%u DIAG st=%lu err=0x%08lX txerr=%u rxerr=%u free=%u "
                    "| irq=%lu ok=%lu dlc=%lu id=%lu byte=%lu rderr=%lu "
                    "| txok=%lu txbusy=%lu txerr_cnt=%lu buserr=%lu(%lu)\r\n",
                    (unsigned)(port + 1U),
                    (unsigned long)HAL_CAN_GetState(s_port[port]),
                    (unsigned long)HAL_CAN_GetError(s_port[port]),
                    (unsigned)((s_port[port]->Instance->ESR >> 16) & 0xFFU),
                    (unsigned)(s_port[port]->Instance->ESR >> 24) & 0xFFU,
                    (unsigned)HAL_CAN_GetTxMailboxesFreeLevel(s_port[port]),
                    (unsigned long)s_dbg_rx_irq[port],
                    (unsigned long)s_dbg_rx_ok[port],
                    (unsigned long)s_dbg_rx_bad[port],
                    (unsigned long)s_dbg_rx_wrong_id[port],
                    (unsigned long)s_dbg_rx_wrong_byte[port],
                    (unsigned long)s_dbg_rx_read_err[port],
                    (unsigned long)s_dbg_tx_ok[port],
                    (unsigned long)s_dbg_tx_busy[port],
                    (unsigned long)s_dbg_tx_err[port],
                    (unsigned long)s_dbg_can_err[port],
                    (unsigned long)s_dbg_can_err_code[port]);
        }
    }
#endif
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

#if (CAN_PROTO_DEBUG)
    ++s_dbg_rx_irq[port];
#endif

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        uint8_t frame;

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_rx_read_err[port];
#endif
            return;
        }

#if (CAN_PROTO_DEBUG)
        {
            uint8_t k;
            s_dbg_last_id[port] = (uint16_t)header.StdId;
            s_dbg_last_dlc[port] = (uint8_t)header.DLC;
            for (k = 0U; k < 8U; ++k)
                s_dbg_last_data[port][k] = data[k];
        }
#endif

        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
            header.DLC != CAN_PROTO_DLC)
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_rx_bad[port];
#endif
            continue;
        }

        if (header.StdId == s_rx_id[0])
            frame = 0U;
        else if (header.StdId == s_rx_id[1])
            frame = 1U;
        else
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_rx_wrong_id[port];
#endif
            continue;
        }

        if (data[CAN_PROTO_BYTES_PER_FRAME] != frame)
        {
#if (CAN_PROTO_DEBUG)
            ++s_dbg_rx_wrong_byte[port];
#endif
            continue;
        }

        s_isr_mask[port][frame] = 0U;
        {
            uint8_t ch;
            for (ch = 0U; ch < CAN_PROTO_BYTES_PER_FRAME; ++ch)
            {
                if (data[ch] != 0U)
                    s_isr_mask[port][frame] |= (uint8_t)(1U << ch);
                s_isr_raw[port][frame][ch] = data[ch];
            }
            s_isr_raw[port][frame][CAN_PROTO_BYTES_PER_FRAME] = data[CAN_PROTO_BYTES_PER_FRAME];
        }
        s_isr_pending[port] |= (uint8_t)(1U << frame);

#if (CAN_PROTO_DEBUG)
        ++s_dbg_rx_ok[port];
#endif
    }
}

/* FIFO overrun: frames were lost because the task did not run in time. */
void HAL_CAN_RxFifo0MsgPendingCallback_Overrun(CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    CAN_DBG("CAN RX FIFO0 OVERRUN (a frame was lost)\r\n");
}

/* Bus error / warning: indicates wiring, termination or baudrate problems. */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t port;

    if (!s_ready)
        return;

    port = (hcan->Instance == s_port[0]->Instance) ? 0U : 1U;

#if (CAN_PROTO_DEBUG)
    ++s_dbg_can_err[port];
    s_dbg_can_err_code[port] = HAL_CAN_GetError(hcan);
#endif
}

#if (CAN_PROTO_DEBUG)
/* Called from the task, not from the interrupt: prints the last raw frame
 * so the byte layout sent by the master can be verified. */
void CanProto_DebugPrintLastRx(void)
{
    uint8_t port;

    for (port = 0U; port < 2U; ++port)
    {
        CAN_DBG("CAN%u last raw: id=0x%03X dlc=%u data=%02X %02X %02X %02X "
                "%02X %02X %02X %02X\r\n",
                (unsigned)(port + 1U), (unsigned)s_dbg_last_id[port],
                (unsigned)s_dbg_last_dlc[port],
                s_dbg_last_data[port][0], s_dbg_last_data[port][1],
                s_dbg_last_data[port][2], s_dbg_last_data[port][3],
                s_dbg_last_data[port][4], s_dbg_last_data[port][5],
                s_dbg_last_data[port][6], s_dbg_last_data[port][7]);
    }
}
#endif
