#include "CAN.h"
#include <string.h>

/* Set to 0 after debugging. */
#ifndef CANM_DEBUG
#define CANM_DEBUG 1
#endif
#if CANM_DEBUG
#include <stdio.h>
#include "STM32PrintfUART.h"
#endif

/* Shared bxCAN filter banks: CAN1 = 0..13, CAN2 = 14..27. */
#define BANK_SPLIT 14u
#define NOTIFICATIONS (CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_RX_FIFO0_MSG_PENDING | \
                       CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_ERROR | CAN_IT_BUSOFF)

typedef struct {
    uint16_t tx, rx;
    uint8_t width, tx_parts, rx_parts, max_command;
} Slave;
static const Slave slaves[CANM_SLAVE_COUNT] = {
    {0x100, 0x200, 6u, 2u, 2u, 1u}, {0x110, 0x210, 6u, 2u, 2u, 1u},
    {0x120, 0x220, 7u, 2u, 4u, CANM_LAMP_ON}, {0x130, 0x230, 7u, 2u, 4u, CANM_LAMP_ON},
    {0x140, 0x240, 6u, 3u, 3u, CANM_LAMP_ON}
};
typedef enum { IDLE, NEXT, SEND, TX_PENDING, REPLY } Phase;
static CAN_HandleTypeDef *ports[2];
static bool ready;
uint8_t CANM_IoCommands[2][CANM_OUTPUT_COUNT];
uint8_t CANM_PushLampCommands[2][CANM_PUSH_COUNT];
uint8_t CANM_SignalCommands[CANM_SIGNAL_COUNT];
CANM_Result CANM_Results[CANM_SLAVE_COUNT];
uint8_t CANM_IoFeedback[2][CANM_OUTPUT_COUNT];
uint8_t CANM_PushLampFeedback[2][CANM_PUSH_COUNT];
uint8_t CANM_PushButtons[2][CANM_PUSH_COUNT];
uint8_t CANM_SignalFeedback[CANM_SIGNAL_COUNT];
static uint8_t scan_commands[CANM_SLAVE_COUNT][CANM_SIGNAL_COUNT];
static uint8_t rx[4u * 7u];
static uint8_t slave, port, frame, origin;
static bool retried;
static CANM_Status first_failure;
static uint32_t response_ms, tx_ms;
/* Shared with IRQ callbacks; Process changes these with IRQs masked. */
static volatile Phase phase;
static volatile uint8_t rx_mask;
static volatile uint32_t stamp, mailbox, errors[2];

#if CANM_DEBUG
typedef enum { D_QUEUE, D_DONE, D_LATE, D_ADD_FAIL, D_SEND_TO,
               D_TX_TO, D_RX, D_RX_TO, D_OK } DebugKind;
typedef struct {
    uint32_t tick, detail, reg, id;
    uint8_t bus, part, kind, dlc, len, ext, remote, data[8];
} DebugEvent;
#define DEBUG_CAP 128u
static DebugEvent debug_q[DEBUG_CAP];
static volatile uint8_t debug_head, debug_tail;
static volatile uint32_t debug_dropped;

static void debug_capture(DebugKind kind, uint8_t bus, uint32_t id, uint8_t part,
                          uint32_t detail, uint32_t reg, const uint8_t *data,
                          uint32_t dlc, bool ext, bool remote)
{
    uint32_t key = __get_PRIMASK();
    uint8_t next;
    __disable_irq();
    next = (uint8_t)((debug_head + 1u) % DEBUG_CAP);
    if (next != debug_tail) {
        DebugEvent *e = &debug_q[debug_head];
        e->tick = HAL_GetTick();
        e->id = id;
        e->bus = bus;
        e->part = part;
        e->kind = (uint8_t)kind;
        e->detail = detail;
        e->reg = reg;
        e->dlc = (uint8_t)dlc;
        e->ext = ext;
        e->remote = remote;
        e->len = data && !remote ? (uint8_t)(dlc > 8u ? 8u : dlc) : 0u;
        if (e->len != 0u) memcpy(e->data, data, e->len);
        debug_head = next;
    } else {
        ++debug_dropped;
    }
    __set_PRIMASK(key);
}

#define debug_record(kind, id, part, detail, reg) \
    debug_capture(kind, port + 1u, id, part, detail, reg, NULL, 0u, false, false)

static void debug_flush_one(void)
{
    static const char *const names[] = {
        "QUEUE", "TX_OK", "TX_LATE", "ADD_FAIL", "SEND_TO",
        "TX_TO", "RX", "RX_TO", "OK"
    };
    static const char hex[] = "0123456789ABCDEF";
    static uint32_t reported;
    uint32_t dropped = debug_dropped;
    char line[112];
    int n;
    DebugEvent e;
    uint8_t i;
    if (dropped != reported) {
        n = snprintf(line, sizeof line, "CAN LOG_DROP=%lu\r\n", (unsigned long)dropped);
        if (n <= 0 || (size_t)n >= sizeof line || !UART_LogTryWrite(line, (size_t)n)) return;
        reported = dropped;
    }
    if (debug_tail == debug_head) return;
    e = debug_q[debug_tail];
    if (e.kind == D_QUEUE || e.kind == D_RX) {
        n = snprintf(line, sizeof line, "CAN t=%lu b=%u %s id=%0*lX %s %s dlc=%u data=",
                     (unsigned long)e.tick, (unsigned)e.bus,
                     e.kind == D_QUEUE ? "TX_QUEUE" : "RX",
                     e.ext ? 8 : 3, (unsigned long)e.id, e.ext ? "EXT" : "STD",
                     e.remote ? "RTR" : "DATA", (unsigned)e.dlc);
        if (n < 0 || (size_t)n + 3u * e.len + 2u > sizeof line) return;
        for (i = 0; i < e.len; ++i) {
            if (i != 0u) line[n++] = ' ';
            line[n++] = hex[e.data[i] >> 4];
            line[n++] = hex[e.data[i] & 15u];
        }
        line[n++] = '\r';
        line[n++] = '\n';
    } else {
        n = snprintf(line, sizeof line, "CAN t=%lu b=%u id=%03lX p=%u %s x=%lX r=%lX\r\n",
                     (unsigned long)e.tick, (unsigned)e.bus, (unsigned long)e.id,
                     (unsigned)e.part, names[e.kind], (unsigned long)e.detail,
                     (unsigned long)e.reg);
        if (n <= 0 || (size_t)n >= sizeof line) return;
    }
    if (UART_LogTryWrite(line, (size_t)n))
        debug_tail = (uint8_t)((debug_tail + 1u) % DEBUG_CAP);
}
#else
#define debug_record(kind, id, part, detail, reg) ((void)0)
#endif

static bool expired(uint32_t now, uint32_t then, uint32_t interval)
{
    return (uint32_t)(now - then) >= interval;
}

static HAL_StatusTypeDef filters(CAN_HandleTypeDef *h, uint32_t base)
{
    uint32_t i;
    CAN_FilterTypeDef f = {0};
    f.SlaveStartFilterBank = BANK_SPLIT;
    f.FilterMode = CAN_FILTERMODE_IDLIST;
    f.FilterScale = CAN_FILTERSCALE_16BIT;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    /* One bank per board: four exact standard DATA IDs, with repeats
       for unused slots. In 16-bit list mode the mask fields are IDs too. */
    for (i = 0; i < CANM_SLAVE_COUNT; ++i) {
        const Slave *s = &slaves[i];
        f.FilterBank = base + i;
        f.FilterActivation = CAN_FILTER_ENABLE;
        f.FilterIdLow = (uint32_t)s->rx << 5;
        f.FilterMaskIdLow = (uint32_t)(s->rx + 1u) << 5;
        f.FilterIdHigh = (uint32_t)(s->rx + (s->rx_parts > 2u ? 2u : 0u)) << 5;
        f.FilterMaskIdHigh = (uint32_t)(s->rx + (s->rx_parts > 3u ? 3u : 0u)) << 5;
        if (HAL_CAN_ConfigFilter(h, &f) != HAL_OK) return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef CANM_Init(CAN_HandleTypeDef *a, CAN_HandleTypeDef *b,
                            uint32_t reply_timeout, uint32_t send_timeout)
{
    if (ready || !a || !b || a->Instance != CAN1 || b->Instance != CAN2 ||
        !reply_timeout || !send_timeout || reply_timeout > 0x7FFFFFFFu ||
        send_timeout > 0x7FFFFFFFu) return HAL_ERROR;
    if (filters(a, 0u) != HAL_OK || filters(b, BANK_SPLIT) != HAL_OK)
        return HAL_ERROR;
    if (HAL_CAN_Start(a) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(b) != HAL_OK) {
        (void)HAL_CAN_Stop(a);
        return HAL_ERROR;
    }
    ports[0] = a;
    ports[1] = b;
    response_ms = reply_timeout;
    tx_ms = send_timeout;
    if (HAL_CAN_ActivateNotification(a, NOTIFICATIONS) != HAL_OK ||
        HAL_CAN_ActivateNotification(b, NOTIFICATIONS) != HAL_OK) {
        (void)HAL_CAN_DeactivateNotification(a, NOTIFICATIONS);
        (void)HAL_CAN_DeactivateNotification(b, NOTIFICATIONS);
        (void)HAL_CAN_Stop(b);
        (void)HAL_CAN_Stop(a);
        return HAL_ERROR;
    }
    ready = true;
    return HAL_OK;
}

static uint8_t *command_array(uint8_t index)
{
    if (index < CANM_PUSH_120) return CANM_IoCommands[index];
    if (index < CANM_SIGNAL_140) return CANM_PushLampCommands[index - CANM_PUSH_120];
    return CANM_SignalCommands;
}

static bool valid_commands(const Slave *s, const uint8_t *values, uint8_t count)
{
    uint8_t i;
    if (!values || count != s->width * s->tx_parts) return false;
    for (i = 0; i < count; ++i)
        if (values[i] > s->max_command) return false;
    return true;
}

bool CANM_SetCommands(uint8_t index, const uint8_t *values, uint8_t count)
{
    if (index >= CANM_SLAVE_COUNT || !valid_commands(&slaves[index], values, count)) return false;
    memmove(command_array(index), values, count);
    return true;
}

bool CANM_SetOutputs(uint8_t index, const uint8_t values[CANM_OUTPUT_COUNT])
{
    return index < CANM_PUSH_120 && CANM_SetCommands(index, values, CANM_OUTPUT_COUNT);
}

static bool start_scan(bool reset_results)
{
    uint8_t i;
    if (!ready || phase != IDLE) return false;
    for (i = 0; i < CANM_SLAVE_COUNT; ++i) {
        uint8_t count = slaves[i].width * slaves[i].tx_parts;
        uint8_t *values = command_array(i);
        if (!valid_commands(&slaves[i], values, count)) return false;
        memcpy(scan_commands[i], values, count);
    }
    if (reset_results) {
        memset(CANM_Results, 0, sizeof CANM_Results);
        for (i = 0; i < CANM_SLAVE_COUNT; ++i)
            CANM_Results[i].status = CANM_PENDING;
    }
    slave = 0u;
    port = 0u;
    phase = NEXT;
    return true;
}

bool CANM_StartScan(void) { return start_scan(true); }

bool CANM_IsBusy(void) { return phase != IDLE; }

bool CANM_GetResult(uint8_t index, CANM_Result *out)
{
    if (!out || index >= CANM_SLAVE_COUNT) return false;
    *out = CANM_Results[index];
    return true;
}

uint32_t CANM_GetErrors(uint8_t p) { return p >= 1u && p <= 2u ? errors[p - 1u] : 0u; }

static void begin_attempt(uint32_t now)
{
    rx_mask = 0u;
    frame = 0u;
    mailbox = 0u;
    stamp = now;
    phase = SEND;
}

static void finish(CANM_Status status, uint32_t now)
{
    const Slave *s = &slaves[slave];
    CANM_Result *r = &CANM_Results[slave];
    uint8_t feedback_count = s->width * s->tx_parts;
    r->first_failure = first_failure;
    r->port = port + 1u;
    r->completed_ms = now;
    if (status == CANM_OK) {
        memcpy(r->feedback, rx, feedback_count);
        if (slave < CANM_PUSH_120) {
            memcpy(CANM_IoFeedback[slave], rx, CANM_OUTPUT_COUNT);
        } else if (slave < CANM_SIGNAL_140) {
            uint8_t index = slave - CANM_PUSH_120;
            memcpy(r->buttons, rx + feedback_count, CANM_PUSH_COUNT);
            memcpy(CANM_PushLampFeedback[index], r->feedback, CANM_PUSH_COUNT);
            memcpy(CANM_PushButtons[index], r->buttons, CANM_PUSH_COUNT);
        } else {
            memcpy(CANM_SignalFeedback, rx, CANM_SIGNAL_COUNT);
        }
    } else {
        port = origin;
    }
    r->status = status;
    ++slave;
    phase = NEXT;
}

static void fail(CANM_Status status, uint32_t now)
{
    /* ABRQ is asynchronous. SEND waits for all mailboxes to be free
       before reusing a port, even if automatic retransmission was enabled. */
    if (phase == TX_PENDING && mailbox != 0u)
        (void)HAL_CAN_AbortTxRequest(ports[port], mailbox);
    if (!retried) {
        retried = true;
        first_failure = status;
        port ^= 1u;
        begin_attempt(now);
    } else {
        finish(status, now);
    }
}

static void send_frame(uint32_t now)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint32_t mb;
    const Slave *s = &slaves[slave];
    if (HAL_CAN_GetTxMailboxesFreeLevel(ports[port]) != 3u) return;
    header.StdId = (uint32_t)s->tx + frame;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = s->width + 1u;
    memcpy(data, scan_commands[slave] + s->width * frame, s->width);
    data[s->width] = frame;
    if (HAL_CAN_AddTxMessage(ports[port], &header, data, &mb) != HAL_OK) {
        debug_record(D_ADD_FAIL, (uint16_t)header.StdId, frame, HAL_CAN_GetError(ports[port]),
                     ports[port]->Instance->ESR);
        fail(CANM_TX_FAILED, now);
        return;
    }
    mailbox = mb;
    phase = TX_PENDING;
#if CANM_DEBUG
    debug_capture(D_QUEUE, port + 1u, header.StdId, frame, mb, 0u, data, header.DLC, false, false);
#endif
}

void CANM_Process(void)
{
    uint32_t key, now;
    if (!ready) return;
    key = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    switch (phase) {
    case NEXT:
        if (slave == CANM_SLAVE_COUNT) { phase = IDLE; break; }
        origin = port;
        retried = false;
        first_failure = CANM_NOT_RUN;
        begin_attempt(now);
        break;
    case SEND:
    case TX_PENDING:
        if (expired(now, stamp, tx_ms)) {
            debug_record(phase == SEND ? D_SEND_TO : D_TX_TO,
                         (uint16_t)(slaves[slave].tx + frame), frame, ports[port]->Instance->TSR,
                         ports[port]->Instance->ESR);
            fail(CANM_TX_FAILED, now);
        } else if (phase == SEND) send_frame(now);
        break;
    case REPLY:
        if (rx_mask == (uint8_t)((1u << slaves[slave].rx_parts) - 1u)) {
            debug_record(D_OK, slaves[slave].rx, frame, rx_mask, 0u);
            finish(CANM_OK, now);
        } else if (expired(now, stamp, response_ms)) {
            debug_record(D_RX_TO, slaves[slave].rx, frame, rx_mask,
                         ports[port]->Instance->ESR);
            fail(CANM_NO_REPLY, now);
        }
        break;
    default:
        break;
    }
    __set_PRIMASK(key);
#if CANM_DEBUG
    /* Main context only; printf must never run with IRQs masked. */
    if (key == 0u && __get_IPSR() == 0u) debug_flush_one();
#endif
}

bool CANM_ProcessContinuous(void)
{
    if (phase == IDLE && !start_scan(false)) {
        CANM_Process(); /* Keep draining logs even if commands are invalid. */
        return false;
    }
    CANM_Process();
    return true;
}

static void tx_done(CAN_HandleTypeDef *h, uint32_t mb)
{
    uint32_t now;
    if (phase != TX_PENDING || ports[port] != h || mailbox != mb) return;
    now = HAL_GetTick();
    if (expired(now, stamp, tx_ms)) {
        debug_record(D_LATE, (uint16_t)(slaves[slave].tx + frame), frame, mb, ports[port]->Instance->ESR);
        return;
    }
    debug_record(D_DONE, (uint16_t)(slaves[slave].tx + frame), frame, mb, 0u);
    mailbox = 0u;
    if (frame + 1u < slaves[slave].tx_parts) {
        ++frame;
        stamp = now; /* TX deadline is per frame, including mailbox wait. */
        phase = SEND;
    } else { stamp = now; phase = REPLY; }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *h) { tx_done(h, CAN_TX_MAILBOX0); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *h) { tx_done(h, CAN_TX_MAILBOX1); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *h) { tx_done(h, CAN_TX_MAILBOX2); }

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    uint8_t count;
    /* bxCAN FIFO depth is 3. Bound ISR work even if traffic keeps arriving. */
    for (count = 0; count < 3u && HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0); ++count) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8], i, bit, part, required_tx;
        const Slave *s;
        uint32_t now;
        if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
#if CANM_DEBUG
        debug_capture(D_RX, h == ports[0] ? 1u : 2u,
                      header.IDE == CAN_ID_STD ? header.StdId : header.ExtId,
                      0u, 0u, 0u, data, header.DLC,
                      header.IDE != CAN_ID_STD, header.RTR != CAN_RTR_DATA);
#endif
        if (phase != TX_PENDING && phase != REPLY && !(phase == SEND && frame > 0u)) continue;
        s = &slaves[slave];
        if (ports[port] != h || header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
            header.StdId < s->rx || header.StdId >= (uint32_t)s->rx + s->rx_parts ||
            header.DLC != s->width + 1u) continue;
        part = (uint8_t)(header.StdId - s->rx);
        if (data[s->width] != part) continue;
        now = HAL_GetTick();
        if (phase == REPLY ? expired(now, stamp, response_ms) : expired(now, stamp, tx_ms)) continue;
        /* Status parts may arrive early; button parts require the last TX queued. */
        required_tx = part < s->tx_parts ? part : s->tx_parts - 1u;
        if (phase != REPLY && (required_tx > frame ||
            (phase == SEND && required_tx == frame))) continue;
        for (i = 0; i < s->width && data[i] <= 1u; ++i) {}
        if (i != s->width) continue;
        bit = (uint8_t)(1u << part);
        if ((rx_mask & bit) != 0u) continue;
        memcpy(rx + s->width * part, data, s->width);
        rx_mask |= bit;
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h)
{
    if (h == ports[0]) errors[0] |= HAL_CAN_GetError(h);
    else if (h == ports[1]) errors[1] |= HAL_CAN_GetError(h);
}
