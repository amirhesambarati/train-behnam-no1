#include "can.h"
#include "digital_out.h"
#include "uart.h"
#include <string.h>

#define RXQ 32u
#define REPLYQ 16u
#define IRQ_MASK (CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN | \
                  CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE | \
                  CAN_IT_ERROR_WARNING | CAN_IT_ERROR)

typedef struct { uint32_t tick; uint16_t id; uint8_t n, data[8]; } Frame;
typedef struct {
    CAN_HandleTypeDef *h;
    Frame rx[RXQ];
    volatile uint8_t head, tail, lost, off;
    volatile uint32_t rx_dropped, error_bits;
    uint32_t invalid, reply_dropped, tx_failed;
    uint32_t reply[REPLYQ];
    uint8_t rh, rt, first, part, cancelling, purge_tx;
    volatile uint8_t active;
    uint16_t first_bits, status;
    uint32_t first_tick, tx_tick;
    volatile uint32_t mb, irq_tx_tick;
    volatile uint8_t event;
    Frame sent;
} Bus;
static Bus buses[2];
static uint16_t rx_base, tx_base;
static uint8_t initialized, attempted;

static uint32_t lock(void)
{
    uint32_t p = __get_PRIMASK();
    __disable_irq(); __DMB();
    return p;
}
static void unlock(uint32_t p) { __DMB(); __set_PRIMASK(p); }
static Bus *find(CAN_HandleTypeDef *h)
{
    return h == buses[0].h ? &buses[0] : h == buses[1].h ? &buses[1] : NULL;
}
static HAL_StatusTypeDef filter(Bus *b, uint32_t bank, uint16_t id)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = bank;
    f.SlaveStartFilterBank = 14u;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = (uint32_t)id << 5;
    f.FilterMaskIdHigh = 0xFFE0u;
    f.FilterMaskIdLow = 0x0006u; /* Require standard ID and data frame. */
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = CAN_FILTER_ENABLE;
    return HAL_CAN_ConfigFilter(b->h, &f);
}
uint8_t BoardCan_Init(CAN_HandleTypeDef *a, CAN_HandleTypeDef *b)
{
    unsigned i;
    uint32_t bank;
    if (attempted) return initialized;
    attempted = 1u;
    if (a == NULL || b == NULL || a->Instance != CAN1 || b->Instance != CAN2) return 0u;
    buses[0].h = a; buses[1].h = b;
    rx_base = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET ? 0x120u : 0x100u;
    tx_base = rx_base + 0x10u;
    for (i = 0; i < 2u; ++i) {
        bank = i * 14u;
        if (filter(&buses[i], bank, rx_base) != HAL_OK ||
            filter(&buses[i], bank + 1u, rx_base + 1u) != HAL_OK) return 0u;
    }
    for (i = 0; i < 2u; ++i)
        if (HAL_CAN_Start(buses[i].h) != HAL_OK) return 0u;
    for (i = 0; i < 2u; ++i)
        if (HAL_CAN_ActivateNotification(buses[i].h, IRQ_MASK) != HAL_OK) return 0u;
    initialized = 1u;
    return 1u;
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    CAN_RxHeaderTypeDef hdr;
    Frame f;
    unsigned budget;
    Bus *b = find(h);
    uint8_t next;
    if (b == NULL) return;
    for (budget = 0u; budget < 3u && HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0) != 0u; ++budget) {
        /* HAL clamps DLC 9..15 to 8; keep raw DLC for protocol validation. */
        f.n = (uint8_t)(h->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDTR & CAN_RDT0R_DLC);
        if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &hdr, f.data) != HAL_OK) {
            ++b->rx_dropped; b->lost = 1u; break;
        }
        if (hdr.IDE != CAN_ID_STD || hdr.RTR != CAN_RTR_DATA) continue;
        f.tick = HAL_GetTick(); f.id = (uint16_t)hdr.StdId;
        next = (b->head + 1u) % RXQ;
        if (next == b->tail) { ++b->rx_dropped; b->lost = 1u; continue; }
        b->rx[b->head] = f;
        __DMB(); b->head = next;
    }
}
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
    Bus *b = find(h);
    uint32_t e;
    if (b == NULL) return;
    e = HAL_CAN_GetError(h);
    b->error_bits |= e;
    if (e & HAL_CAN_ERROR_RX_FOV0) { ++b->rx_dropped; b->lost = 1u; }
    if (e & HAL_CAN_ERROR_BOF) { b->lost = 1u; b->off = 1u; }
    (void)HAL_CAN_ResetError(h);
}
static void tx_irq(CAN_HandleTypeDef *h, uint32_t mb, uint8_t event)
{
    Bus *b = find(h);
    if (b != NULL && b->active && b->mb == mb) {
        b->irq_tx_tick = HAL_GetTick(); b->event = event;
    }
}
#define TX_CB(n) \
void HAL_CAN_TxMailbox##n##CompleteCallback(CAN_HandleTypeDef *h) { tx_irq(h, CAN_TX_MAILBOX##n, 1u); } \
void HAL_CAN_TxMailbox##n##AbortCallback(CAN_HandleTypeDef *h) { tx_irq(h, CAN_TX_MAILBOX##n, 2u); }
TX_CB(0)
TX_CB(1)
TX_CB(2)

static uint8_t take(Bus *b, Frame *f, uint8_t *off, uint8_t *lost)
{
    uint8_t ok = 0u;
    uint32_t key = lock();
    *off = b->off; b->off = 0u;
    *lost = b->lost; b->lost = 0u;
    if (*lost) b->tail = b->head;
    if (b->head != b->tail) {
        *f = b->rx[b->tail]; b->tail = (b->tail + 1u) % RXQ; ok = 1u;
    }
    unlock(key);
    return ok;
}
static void parse(Bus *b, const Frame *f)
{
    uint16_t bits = 0u;
    unsigned i;
    uint8_t next;
    uint8_t front = f->id == rx_base;
    if ((f->id != rx_base && f->id != rx_base + 1u) || f->n != (front ? 8u : 4u)) goto invalid;
    for (i = 0; i < f->n; ++i) {
        if (f->data[i] > 1u) goto invalid;
        bits |= (uint16_t)((uint16_t)f->data[i] << i);
    }
    if (front) { b->first = 1u; b->first_tick = f->tick; b->first_bits = bits; return; }
    if (!b->first || (uint32_t)(f->tick - b->first_tick) > BOARD_CAN_FRAME_GAP_MS) goto invalid;
    b->first = 0u;
    DigitalOut_Command(b->first_bits | (uint16_t)(bits << 8));
    next = (b->rh + 1u) % REPLYQ;
    if (next == b->rt) { ++b->reply_dropped; return; }
    b->reply[b->rh] = f->tick; b->rh = next;
    return;
invalid:
    b->first = 0u; ++b->invalid;
}
static void pop_reply(Bus *b) { b->rt = (b->rt + 1u) % REPLYQ; b->part = 0u; }
static void service_tx(Bus *b, unsigned number)
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t now = HAL_GetTick();
    uint32_t key, dt, mailbox, stamp = 0u;
    uint8_t event = 0u, bad;
    unsigned i;
    if (b->active) {
        key = lock();
        event = b->event;
        stamp = b->irq_tx_tick;
        if (event == 0u && (b->purge_tx || (uint32_t)(now - b->tx_tick) >= BOARD_CAN_TX_BUDGET_MS)) {
            if (!b->cancelling) {
                b->cancelling = 1u;
                /* TSR has write-one-to-clear completion bits: no read-modify-write. */
                b->h->Instance->TSR = b->mb == CAN_TX_MAILBOX0 ? CAN_TSR_ABRQ0 :
                    b->mb == CAN_TX_MAILBOX1 ? CAN_TSR_ABRQ1 : CAN_TSR_ABRQ2;
            }
            /* Do not recycle this mailbox while an old completion IRQ is pending. */
            if (!HAL_CAN_IsTxMessagePending(b->h, b->mb) &&
                !(b->h->Instance->TSR & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)))
                event = 2u;
        }
        if (event != 0u) { b->active = 0u; b->event = 0u; }
        unlock(key);
        if (event == 0u) return;
        if (event == 1u)
            BoardUart_CanFrame(number, 1u, b->sent.id, b->sent.n, b->sent.data, stamp);
        bad = (uint8_t)(event != 1u || b->purge_tx || b->cancelling);
        if (bad) ++b->tx_failed;
        if (b->purge_tx) { b->purge_tx = 0u; b->part = 0u; }
        else if (bad || b->part != 0u) pop_reply(b);
        else b->part = 1u;
    } else if (b->purge_tx) { b->purge_tx = 0u; b->part = 0u; }
    if (b->rt == b->rh || (b->h->Instance->ESR & CAN_ESR_BOFF) != 0u) return;
    dt = (uint32_t)(now - b->reply[b->rt]);
    if (dt < BOARD_CAN_REPLY_MS) return;
    if (dt >= BOARD_CAN_REPLY_MS + BOARD_CAN_TX_BUDGET_MS) {
        if (b->part) ++b->tx_failed; else ++b->reply_dropped;
        pop_reply(b); return;
    }
    if (!b->part) b->status = DigitalOut_State();
    memset(b->sent.data, 0, sizeof b->sent.data);
    b->sent.id = tx_base + b->part;
    b->sent.n = b->part ? 4u : 8u;
    for (i = 0; i < b->sent.n; ++i)
        b->sent.data[i] = (uint8_t)((b->status >> (i + (b->part ? 8u : 0u))) & 1u);
    hdr.StdId = b->sent.id; hdr.IDE = CAN_ID_STD; hdr.RTR = CAN_RTR_DATA; hdr.DLC = b->sent.n;
    key = lock();
    if (!b->off && HAL_CAN_GetTxMailboxesFreeLevel(b->h) != 0u &&
        HAL_CAN_AddTxMessage(b->h, &hdr, b->sent.data, &mailbox) == HAL_OK) {
        b->mb = mailbox;
        b->tx_tick = now; b->event = 0u; b->cancelling = 0u; b->active = 1u;
    }
    unlock(key);
}
void BoardCan_Service(void)
{
    Frame f;
    uint8_t off, lost, has;
    unsigned i, n;
    Bus *b;
    if (!initialized) return;
    for (n = 0; n < 4u; ++n) for (i = 0; i < 2u; ++i) {
        b = &buses[i];
        has = take(b, &f, &off, &lost);
        if (lost) b->first = 0u;
        if (off) {
            b->reply_dropped += (b->rh + REPLYQ - b->rt) % REPLYQ;
            b->rt = b->rh; b->purge_tx = 1u;
        }
        if (has) {
            BoardUart_CanFrame(i + 1u, 0u, f.id, f.n, f.data, f.tick);
            parse(b, &f);
        }
    }
    for (i = 0; i < 2u; ++i) service_tx(&buses[i], i + 1u);
}
BoardCanStats BoardCan_GetStats(unsigned bus)
{
    BoardCanStats s = {0};
    Bus *b;
    uint32_t key;
    if (bus < 1u || bus > 2u) return s;
    b = &buses[bus - 1u]; key = lock();
    s.rx_dropped = b->rx_dropped; s.invalid = b->invalid;
    s.reply_dropped = b->reply_dropped; s.tx_failed = b->tx_failed;
    s.error_bits = b->error_bits;
    unlock(key); return s;
}
