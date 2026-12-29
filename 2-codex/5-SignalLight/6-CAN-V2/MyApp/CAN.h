#ifndef CAN_PROTO_H
#define CAN_PROTO_H
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Start both CAN ports with fixed IDs. Returns a HAL status. */
HAL_StatusTypeDef CanProto_Init(CAN_HandleTypeDef *first, CAN_HandleTypeDef *second);
/* Main loop: apply commands and service delayed replies on the RX port. */
void CanProto_Task(void);
/* Main-loop only; no-op when DEBUG_UART_LOG is disabled. */
void CanProto_DebugTask(void);
/* Read at runtime with the debugger; drop counters wrap on overflow. */
extern volatile uint32_t CanProto_RxDropped[2], CanProto_TxDropped[2];
extern volatile uint32_t CanProto_LastError[2];

#ifdef __cplusplus
}
#endif

#endif
