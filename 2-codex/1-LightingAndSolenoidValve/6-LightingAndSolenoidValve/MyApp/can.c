/**
 * @file    can.c
 * @brief   Interrupt driven, non-blocking CAN1/CAN2 library.
 */
#include "can.h"
#include "digital_out.h"
#include <string.h>

/* --------------------------------------------------------------------------
 * Private types
 * ------------------------------------------------------------------------ */
#define CAN_EVENT_QUEUE_SIZE   32U

typedef struct
{
    can_bus_t bus;
    can_dir_t dir;
    uint32_t  id;
    uint8_t   len;
    uint8_t   data[8];
} can_event_t;

typedef struct
{
    CAN_HandleTypeDef *hcan;
    uint8_t  rx_buf[CAN_PACKET_LEN];
    uint8_t  rx_frame_mask;      /* bit0: frame0 received, bit1: frame1 */
    bool     packet_ready;       /* full packet waiting to be applied */
    uint32_t rx_complete_tick;
    bool     tx_pending;
    uint8_t  tx_stage;           /* 0: send frame0, 1: send frame1 */
    uint8_t  tx_buf[CAN_PACKET_LEN];
} can_ctx_t;

/* --------------------------------------------------------------------------
 * Private variables
 * ------------------------------------------------------------------------ */
static can_ctx_t       s_ctx[CAN_BUS_COUNT];
static can_event_cb_t  s_event_cb;
static uint8_t         s_mode;
static uint32_t        s_rx_ids[CAN_BUS_COUNT][2];
static uint32_t        s_tx_ids[CAN_BUS_COUNT][2];

static can_event_t     s_queue[CAN_EVENT_QUEUE_SIZE];
static volatile uint16_t s_q_head;
static volatile uint16_t s_q_tail;

/* --------------------------------------------------------------------------
 * Private helpers
 * ------------------------------------------------------------------------ */
static void can_event_push(can_bus_t bus, can_dir_t dir,
                           uint32_t id, const uint8_t *data, uint8_t len)
{
    uint16_t next;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();

    next = (uint16_t)((s_q_head + 1U) % CAN_EVENT_QUEUE_SIZE);
    if (next != s_q_tail)
    {
        can_event_t *e = &s_queue[s_q_head];
        e->bus = bus;
        e->dir = dir;
        e->id  = id;
        e->len = len;
        memcpy(e->data, data, len);
        s_q_head = next;
    }

    __set_PRIMASK(primask);
}

static void can_configure_filter(CAN_HandleTypeDef *hcan,
                                 uint32_t bank,
                                 uint32_t std_id)
{
    CAN_FilterTypeDef f;

    memset(&f, 0, sizeof(f));
    f.FilterBank           = bank;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = (uint16_t)((std_id << 5U) & 0xFFFFU);
    f.FilterIdLow          = 0U;
    f.FilterMaskIdHigh     = (uint16_t)((0x7FFU << 5U) & 0xFFFFU);
    f.FilterMaskIdLow      = 0U;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14U;

    (void)HAL_CAN_ConfigFilter(hcan, &f);
}

static int can_bus_from_handle(CAN_HandleTypeDef *hcan)
{
    if (hcan == s_ctx[CAN_BUS_1].hcan)
    {
        return (int)CAN_BUS_1;
    }
    if (hcan == s_ctx[CAN_BUS_2].hcan)
    {
        return (int)CAN_BUS_2;
    }
    return -1;
}

static bool can_send_frame(can_bus_t bus,
                           uint32_t id,
                           const uint8_t *data,
                           uint8_t len)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mailbox;

    memset(&hdr, 0, sizeof(hdr));
    hdr.StdId              = id;
    hdr.ExtId              = 0U;
    hdr.IDE                = CAN_ID_STANDARD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = len;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(s_ctx[bus].hcan, &hdr, (uint8_t *)data, &mailbox) != HAL_OK)
    {
        return false;
    }

    can_event_push(bus, CAN_DIR_TX, id, data, len);
    return true;
}

/* --------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------ */
void can_init(CAN_HandleTypeDef *hcan1,
              CAN_HandleTypeDef *hcan2,
              can_event_cb_t event_cb)
{
    uint32_t i;

    memset(s_ctx, 0, sizeof(s_ctx));
    memset(s_queue, 0, sizeof(s_queue));
    s_q_head   = 0U;
    s_q_tail   = 0U;
    s_event_cb = event_cb;

    s_ctx[CAN_BUS_1].hcan = hcan1;
    s_ctx[CAN_BUS_2].hcan = hcan2;

    /* Read mode pin ONLY once at startup. */
    s_mode = (HAL_GPIO_ReadPin(CAN_MODE_GPIO_Port, CAN_MODE_Pin) == GPIO_PIN_SET) ? 1U : 0U;

    if (s_mode == 0U)
    {
        s_rx_ids[CAN_BUS_1][0] = CAN_MODE0_RX_ID0;
        s_rx_ids[CAN_BUS_1][1] = CAN_MODE0_RX_ID1;
        s_tx_ids[CAN_BUS_1][0] = CAN_MODE0_TX_ID0;
        s_tx_ids[CAN_BUS_1][1] = CAN_MODE0_TX_ID1;

        s_rx_ids[CAN_BUS_2][0] = CAN_MODE0_RX_ID0;
        s_rx_ids[CAN_BUS_2][1] = CAN_MODE0_RX_ID1;
        s_tx_ids[CAN_BUS_2][0] = CAN_MODE0_TX_ID0;
        s_tx_ids[CAN_BUS_2][1] = CAN_MODE0_TX_ID1;
    }
    else
    {
        s_rx_ids[CAN_BUS_1][0] = CAN_MODE1_RX_ID0;
        s_rx_ids[CAN_BUS_1][1] = CAN_MODE1_RX_ID1;
        s_tx_ids[CAN_BUS_1][0] = CAN_MODE1_TX_ID0;
        s_tx_ids[CAN_BUS_1][1] = CAN_MODE1_TX_ID1;

        s_rx_ids[CAN_BUS_2][0] = CAN_MODE1_RX_ID0;
        s_rx_ids[CAN_BUS_2][1] = CAN_MODE1_RX_ID1;
        s_tx_ids[CAN_BUS_2][0] = CAN_MODE1_TX_ID0;
        s_tx_ids[CAN_BUS_2][1] = CAN_MODE1_TX_ID1;
    }

    /* Exact-match filters for the two RX IDs of each bus. */
    can_configure_filter(hcan1, CAN1_FILTER_BANK_0, s_rx_ids[CAN_BUS_1][0]);
    can_configure_filter(hcan1, CAN1_FILTER_BANK_1, s_rx_ids[CAN_BUS_1][1]);
    can_configure_filter(hcan2, CAN2_FILTER_BANK_0, s_rx_ids[CAN_BUS_2][0]);
    can_configure_filter(hcan2, CAN2_FILTER_BANK_1, s_rx_ids[CAN_BUS_2][1]);

    for (i = 0U; i < (uint32_t)CAN_BUS_COUNT; i++)
    {
        (void)HAL_CAN_Start(s_ctx[i].hcan);
        (void)HAL_CAN_ActivateNotification(
            s_ctx[i].hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING |
            CAN_IT_ERROR |
            CAN_IT_BUSOFF |
            CAN_IT_LAST_ERROR_CODE);
    }
}

void can_task(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t i;

    /* Drain RX/TX events and forward them to the UART logger (non-ISR). */
    while (s_q_tail != s_q_head)
    {
        can_event_t ev = s_queue[s_q_tail];
        s_q_tail = (uint16_t)((s_q_tail + 1U) % CAN_EVENT_QUEUE_SIZE);
        if (s_event_cb != NULL)
        {
            s_event_cb(ev.bus, ev.dir, ev.id, ev.data, ev.len);
        }
    }

    for (i = 0U; i < (uint32_t)CAN_BUS_COUNT; i++)
    {
        can_ctx_t *c = &s_ctx[i];

        /* Apply a freshly completed packet to the digital outputs. */
        if (c->packet_ready)
        {
            c->packet_ready = false;
            digital_out_apply_rx(c->rx_buf);
        }

        /* Wait 10 ms after the packet was completed, then transmit. */
        if (c->tx_pending && ((now - c->rx_complete_tick) >= CAN_TX_DELAY_MS))
        {
            if (c->tx_stage == 0U)
            {
                uint8_t j;
                for (j = 0U; j < CAN_PACKET_LEN; j++)
                {
                    c->tx_buf[j] = digital_out_tx_byte(j);
                }

                if (can_send_frame((can_bus_t)i, s_tx_ids[i][0],
                                   c->tx_buf, CAN_FRAME0_LEN))
                {
                    c->tx_stage = 1U;
                }
            }
            else
            {
                if (can_send_frame((can_bus_t)i, s_tx_ids[i][1],
                                   &c->tx_buf[CAN_FRAME0_LEN], CAN_FRAME1_LEN))
                {
                    c->tx_pending = false;
                    c->tx_stage   = 0U;
                }
            }
        }
    }
}

uint8_t can_get_mode(void)
{
    return s_mode;
}

bool can_is_tx_pending(can_bus_t bus)
{
    if ((uint32_t)bus >= (uint32_t)CAN_BUS_COUNT)
    {
        return false;
    }
    return s_ctx[bus].tx_pending;
}

void can_get_last_rx(can_bus_t bus, uint8_t out[CAN_PACKET_LEN])
{
    if (((uint32_t)bus < (uint32_t)CAN_BUS_COUNT) && (out != NULL))
    {
        memcpy(out, s_ctx[bus].rx_buf, CAN_PACKET_LEN);
    }
}

/* --------------------------------------------------------------------------
 * HAL callbacks (interrupt context)
 * ------------------------------------------------------------------------ */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    int b = can_bus_from_handle(hcan);
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    if (b < 0)
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        uint8_t idx;
        uint8_t expected_len;
        uint8_t k;
        bool valid;

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
        {
            break;
        }

        if ((hdr.IDE != CAN_ID_STANDARD) || (hdr.RTR != CAN_RTR_DATA))
        {
            continue;
        }

        if (hdr.StdId == s_rx_ids[b][0])
        {
            idx = 0U;
            expected_len = CAN_FRAME0_LEN;
        }
        else if (hdr.StdId == s_rx_ids[b][1])
        {
            idx = 1U;
            expected_len = CAN_FRAME1_LEN;
        }
        else
        {
            continue;
        }

        if (hdr.DLC != expected_len)
        {
            continue;
        }

        /* Data bytes must be exactly 0 or 1. */
        valid = true;
        for (k = 0U; k < expected_len; k++)
        {
            if (data[k] > 1U)
            {
                valid = false;
                break;
            }
        }
        if (!valid)
        {
            continue;
        }

        memcpy(&s_ctx[b].rx_buf[(idx == 0U) ? 0U : CAN_FRAME0_LEN],
               data, expected_len);
        s_ctx[b].rx_frame_mask |= (uint8_t)(1U << idx);

        can_event_push((can_bus_t)b, CAN_DIR_RX, hdr.StdId, data, expected_len);

        if (s_ctx[b].rx_frame_mask == 0x03U)
        {
            s_ctx[b].rx_frame_mask     = 0U;
            s_ctx[b].packet_ready      = true;
            s_ctx[b].rx_complete_tick  = HAL_GetTick();
            s_ctx[b].tx_pending        = true;
            s_ctx[b].tx_stage          = 0U;
        }
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    /* Automatic bus-off management is enabled in CubeMX; HAL recovers the bus.
       Re-activate RX notification defensively if the peripheral was restarted. */
    if (HAL_CAN_GetState(hcan) == HAL_CAN_STATE_READY)
    {
        (void)HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
}
