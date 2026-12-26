#ifndef BOARD_LIB_CAN_H
#define BOARD_LIB_CAN_H

#include "stm32f4xx_hal.h"
#define BOARD_CAN_FRAME_GAP_MS 20u
#define BOARD_CAN_REPLY_MS 10u
#define BOARD_CAN_TX_BUDGET_MS 100u

typedef struct {
    uint32_t rx_dropped, invalid, reply_dropped, tx_failed, error_bits;
} BoardCanStats;
/* Call once after MX init; false => keep the board disabled. */
uint8_t BoardCan_Init(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2);
void BoardCan_Service(void);
BoardCanStats BoardCan_GetStats(unsigned bus); /* 1 or 2, main context */

#endif
