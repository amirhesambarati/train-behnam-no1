#ifndef PANEL_CAN_H
#define PANEL_CAN_H
#include "PanelConfig.h"
typedef void (*PC_CommandFn)(uint32_t commands, uint32_t tick);
typedef struct { uint32_t rx, invalid, drop, pairs, tx, fail, errors; } PC_Stats;
uint8_t PC_Start(CAN_HandleTypeDef *a,CAN_HandleTypeDef *b,uint8_t mode,PC_CommandFn command);
void PC_RxTask(void);
void PC_TxTask(void);
PC_Stats PC_GetStats(unsigned port);
void PC_RxISR(CAN_HandleTypeDef *h);
void PC_TxISR(CAN_HandleTypeDef *h,uint32_t mailbox,uint8_t ok);
void PC_ErrorISR(CAN_HandleTypeDef *h);
#endif
