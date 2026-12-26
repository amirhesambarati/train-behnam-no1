#ifndef CAN_LOG_H
#define CAN_LOG_H

#include "main.h"  /* CubeMX: includes the STM32 HAL for your target. */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CAN_LOG_OK = 0,
    CAN_LOG_BAD_ARG,
    CAN_LOG_NOT_READY,
    CAN_LOG_FORMAT_ERROR,
    CAN_LOG_TOO_LONG,
    CAN_LOG_TIMEOUT,
    CAN_LOG_HAL_ERROR
} CanLogStatus;

/* Call once after MX_CAN1_Init and MX_CAN2_Init. Installs accept-all RX filters
 * in banks 0 and 14 (split at 14), then starts both controllers. */
CanLogStatus CanLog_Init(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2,
                         uint16_t id1, uint16_t id2, uint32_t queue_timeout_ms);

/* Poll FIFO0 and print up to one frame per port per call. Main loop only. */
void CanLog_RxTask(void);

/* Blocking while waiting for a free mailbox; not ISR-safe. */
CanLogStatus CanLog1(const char *fmt, ...);
CanLogStatus CanLog2(const char *fmt, ...);

#ifdef __cplusplus
}
#endif
#endif
