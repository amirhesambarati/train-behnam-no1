#include "PanelCAN.h"
#include "DigitalInput.h"
#include "DigitalOutput.h"
#include "CurrentMeasurement.h"
#include "STM32PrintfUART.h"
#if PANEL_LOG
#define TRACE_N 32u
typedef struct { uint32_t tick,id,dlc; uint8_t port,event,data[8]; } Trace;
static Trace trace[TRACE_N];
static volatile unsigned trace_head,trace_tail;
static volatile uint32_t trace_drop;
static void trace_push(unsigned port,unsigned event,uint32_t id,uint32_t dlc,const uint8_t *data) {
    uint32_t key=Panel_Lock();
    unsigned next=(trace_head+1u)%TRACE_N;
    if(next==trace_tail) ++trace_drop;
    else {
        Trace *r=&trace[trace_head];
        r->tick=HAL_GetTick(); r->id=id; r->dlc=dlc;
        r->port=(uint8_t)port; r->event=(uint8_t)event;
        for(unsigned i=0;i<8u;i++) r->data[i]=i<dlc?data[i]:0u;
        trace_head=next;
    }
    Panel_Unlock(key);
}
static void trace_task(void) {
    for(unsigned n=0;n<2u && UART_TX_Free()>=96u;n++) {
        uint32_t key=Panel_Lock();
        uint32_t dropped=trace_drop;
        trace_drop=0;
        if(dropped) {
            Panel_Unlock(key);
            printf("CAN trace dropped=%lu\r\n",(unsigned long)dropped);
            continue;
        }
        if(trace_tail==trace_head) { Panel_Unlock(key); break; }
        Trace r=trace[trace_tail]; trace_tail=(trace_tail+1u)%TRACE_N;
        Panel_Unlock(key);
        char line[96];
        static const char * const label[]={"RX","TX_OK","TX_FAIL","TX_TIMEOUT"};
        int pos=snprintf(line,sizeof(line),"[%lu ms] CAN%u %s ID=0x%03lX DLC=%lu DATA=",
            (unsigned long)r.tick,(unsigned)r.port+1u,label[r.event],
            (unsigned long)r.id,(unsigned long)r.dlc);
        if(pos<0 || pos>=(int)sizeof(line)-3) continue;
        for(unsigned i=0;i<8u && i<r.dlc && pos<(int)sizeof(line)-5;i++) {
            static const char hex[]="0123456789ABCDEF";
            line[pos++]=' '; line[pos++]=hex[r.data[i]>>4]; line[pos++]=hex[r.data[i]&15u];
        }
        line[pos++]='\r'; line[pos++]='\n'; line[pos]='\0';
        Log(line);
    }
}
#else
#define trace_push(port,event,id,dlc,data) ((void)0)
#define trace_task() ((void)0)
#endif
#define RX_N 16u
#define JOB_N 8u
#define MAILBOXES (CAN_TX_MAILBOX0|CAN_TX_MAILBOX1|CAN_TX_MAILBOX2)
typedef struct { uint32_t t; uint16_t bits; uint8_t group; } Rx;
typedef struct {
    CAN_HandleTypeDef *h;
    volatile uint8_t head,tail,done,loss;
    volatile uint32_t mailbox;
    volatile PC_Stats s;
    Rx rx[RX_N];
    uint16_t part[2];
    uint8_t have, jhead,jtail,slot,waiting,drain;
    uint32_t time[2], job[JOB_N];
    uint8_t data[8];
    uint32_t epochs[7];
} Port;
static Port ports[2];
static uint32_t rxbase,txbase;
static PC_CommandFn apply;
static Port *find(CAN_HandleTypeDef *h) {
    for(unsigned i=0;i<2;i++) if(ports[i].h==h) return &ports[i];
    return 0;
}
uint8_t PC_Start(CAN_HandleTypeDef *a,CAN_HandleTypeDef *b,uint8_t mode, PC_CommandFn command) {
    if(!a || !b || !command) return 0;
    ports[0].h=a; ports[1].h=b; apply=command;
    rxbase=mode?0x130u:0x120u; txbase=rxbase+0x100u;
    for(unsigned i=0;i<2;i++) {
        CAN_FilterTypeDef f={0};
        f.FilterBank=i?14u:0u; f.SlaveStartFilterBank=14;
        f.FilterMode=CAN_FILTERMODE_IDMASK; f.FilterScale=CAN_FILTERSCALE_32BIT;
        f.FilterIdHigh=rxbase<<5; f.FilterMaskIdHigh=0x7FEu<<5;
        f.FilterMaskIdLow=6; /* match IDE=0 and RTR=0 */
        f.FilterFIFOAssignment=CAN_FILTER_FIFO0; f.FilterActivation=ENABLE;
        if(HAL_CAN_ConfigFilter(ports[i].h,&f)!=HAL_OK) return 0;
    }
    for(unsigned i=0;i<2;i++) {
        CAN_HandleTypeDef *h=ports[i].h;
        if(HAL_CAN_Start(h)!=HAL_OK || HAL_CAN_ActivateNotification(h,
          CAN_IT_RX_FIFO0_MSG_PENDING|CAN_IT_RX_FIFO0_OVERRUN|CAN_IT_TX_MAILBOX_EMPTY|
          CAN_IT_BUSOFF|CAN_IT_ERROR)!=HAL_OK) return 0;
    }
    return 1;
}
void PC_RxISR(CAN_HandleTypeDef *h) {
    Port *p=find(h); if(!p) return;
    for(unsigned k=0;k<3 && HAL_CAN_GetRxFifoFillLevel(h,CAN_RX_FIFO0);k++) {
        CAN_RxHeaderTypeDef r; uint8_t data[8];
        if(HAL_CAN_GetRxMessage(h,CAN_RX_FIFO0,&r,data)!=HAL_OK) { ++p->s.errors; p->loss=1; break; }
        ++p->s.rx;
        trace_push((unsigned)(p-ports),0u,r.IDE==CAN_ID_STD?r.StdId:r.ExtId,
                   r.DLC,data);
        if(r.IDE!=CAN_ID_STD || r.RTR!=CAN_RTR_DATA || r.DLC!=8 ||
           r.StdId<rxbase || r.StdId>rxbase+1u || data[7]!=r.StdId-rxbase) { ++p->s.invalid; continue; }
        uint16_t bits=0; unsigned j=0;
        for(;j<7 && data[j]<=2u;j++) bits|=(uint16_t)((uint32_t)data[j]<<(2u*j));
        if(j!=7) { ++p->s.invalid; continue; }
        unsigned next=(p->head+1u)%RX_N;
        if(next==p->tail) { ++p->s.drop; p->loss=1; continue; }
        p->rx[p->head]=(Rx){HAL_GetTick(),bits,data[7]};
        __DMB(); p->head=(uint8_t)next;
    }
}
void PC_ErrorISR(CAN_HandleTypeDef *h) {
    Port *p=find(h); if(!p) return;
    ++p->s.errors;
    uint32_t e=HAL_CAN_GetError(h);
    if(e&(HAL_CAN_ERROR_RX_FOV0|HAL_CAN_ERROR_BOF)) p->loss=1;
    /* No HAL_ResetError here: HAL owns its error state inside the IRQ. */
}
void PC_TxISR(CAN_HandleTypeDef *h,uint32_t mailbox,uint8_t ok) {
    Port *p=find(h);
    if(p && p->mailbox==mailbox) p->done=ok?1u:2u;
}
static uint8_t peek(Port *p,Rx *r) {
    if(p->loss) { p->loss=0; p->tail=p->head; p->have=0; }
    if(p->tail==p->head) return 0;
    *r=p->rx[p->tail]; return 1;
}
void PC_RxTask(void) {
    /* Bounded work; merge by ISR time across controllers (CAN1 wins ordering ties first). */
    for(unsigned n=0;n<2u*(RX_N-1u);n++) {
        Rx a={0},b={0}; uint32_t key=Panel_Lock();
        uint8_t ha=peek(&ports[0],&a), hb=peek(&ports[1],&b);
        if(!ha && !hb) { Panel_Unlock(key); break; }
        unsigned i=hb && (!ha || (int32_t)(b.t-a.t)<0);
        Port *p=&ports[i]; Rx r=i?b:a;
        p->tail=(uint8_t)((p->tail+1u)%RX_N);
        Panel_Unlock(key);
        unsigned g=r.group, other=g^1u;
        if((uint32_t)(HAL_GetTick()-r.t)>PANEL_PAIR_MS) { p->have=0; continue; }
        if((p->have&(1u<<other)) && (uint32_t)(r.t-p->time[other])>PANEL_PAIR_MS) p->have=0;
        p->part[g]=r.bits; p->time[g]=r.t; p->have|=(uint8_t)(1u<<g);
        if(p->have!=3) continue;
        p->have=0; ++p->s.pairs;
        /* Two bits per lamp, seven lamps per frame. */
        apply((uint32_t)p->part[0]|((uint32_t)p->part[1]<<14),r.t);
        unsigned next=(p->jhead+1u)%JOB_N;
        if(next==p->jtail) { ++p->s.drop; continue; }
        p->job[p->jhead]=r.t; p->jhead=(uint8_t)next;
    }
}
static void finish(Port *p,uint8_t failed) {
    if(failed) ++p->s.fail;
    p->jtail=(uint8_t)((p->jtail+1u)%JOB_N); p->slot=0; p->waiting=0;
}
static void tx(Port *p) {
    if(p->drain) {
        if(HAL_CAN_IsTxMessagePending(p->h,MAILBOXES)) return;
        p->drain=0;
    }
    if(p->jhead==p->jtail) return;
    uint32_t age=HAL_GetTick()-p->job[p->jtail];
    if(p->waiting && p->done) {
        uint8_t done=p->done;
        p->waiting=0;
        trace_push((unsigned)(p-ports),done==1u?1u:2u,txbase+p->slot,8u,p->data);
        if(done!=1) { finish(p,1); return; }
        ++p->s.tx;
        if(p->slot>=2u) DI_Confirm((uint8_t)(p->slot-2u),p->data,p->epochs);
        if(++p->slot==4) { finish(p,0); return; }
    }
    /* Tick quantization: +1 guarantees no start before a nominal 10 ms. */
    if(age<11) return;
    if(age>=PANEL_SEND_MS) {
        if(p->waiting) {
            trace_push((unsigned)(p-ports),3u,txbase+p->slot,8u,p->data);
            (void)HAL_CAN_AbortTxRequest(p->h,p->mailbox); p->drain=1;
        }
        finish(p,1); return;
    }
    if(p->waiting || !HAL_CAN_GetTxMailboxesFreeLevel(p->h)) return;
    if(p->slot<2u) {
        uint16_t faults=DO_Latched();
        uint8_t healthy=CM_Healthy(HAL_GetTick());
        for(unsigned j=0;j<7;j++) p->data[j]=(uint8_t)(healthy && !(faults&(1u<<(7u*p->slot+j))));
    } else {
        DI_Build((uint8_t)(p->slot-2u),p->data,p->epochs);
    }
    p->data[7]=p->slot;
    CAN_TxHeaderTypeDef h={0}; h.StdId=txbase+p->slot; h.IDE=CAN_ID_STD; h.RTR=CAN_RTR_DATA; h.DLC=8;
    uint32_t mailbox, key=Panel_Lock();
    if(HAL_CAN_AddTxMessage(p->h,&h,p->data,&mailbox)==HAL_OK) {
        p->done=0; p->mailbox=mailbox; p->waiting=1;
    }
    Panel_Unlock(key);
}
void PC_TxTask(void) { tx(&ports[0]); tx(&ports[1]); trace_task(); }
PC_Stats PC_GetStats(unsigned port) {
    PC_Stats s={0};
    if(port<2) { uint32_t p=Panel_Lock(); s=ports[port].s; Panel_Unlock(p); }
    return s;
}
