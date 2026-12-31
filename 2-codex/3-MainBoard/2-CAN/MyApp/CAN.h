#ifndef CAN_MASTER_LIBRARY_H
#define CAN_MASTER_LIBRARY_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define CANM_SLAVE_COUNT  5u
#define CANM_OUTPUT_COUNT 12u
#define CANM_PUSH_COUNT    14u
#define CANM_SIGNAL_COUNT  18u
#define CANM_DEFAULT_RESPONSE_MS 20u
#define CANM_DEFAULT_TX_MS       20u

typedef enum {
    CANM_IO_100 = 0, CANM_IO_110, CANM_PUSH_120, CANM_PUSH_130, CANM_SIGNAL_140
} CANM_Slave;

/* Push-button and signal lamps use these wire values. Digital outputs use 0/1. */
typedef enum { CANM_LAMP_OFF = 0, CANM_LAMP_BLINK = 1, CANM_LAMP_ON = 2 } CANM_LampCommand;
typedef enum {
    CANM_NOT_RUN = 0,
    CANM_PENDING,
    CANM_OK,
    CANM_NO_REPLY,
    CANM_TX_FAILED,
    CANM_DISABLED
} CANM_Status;

typedef struct {
    CANM_Status status;
    CANM_Status first_failure; /* NOT_RUN if no failover */
    uint8_t port;             /* 1 or 2; 0 when not attempted */
    uint8_t feedback[CANM_SIGNAL_COUNT]; /* first 12/14/18 entries by board type */
    uint8_t buttons[CANM_PUSH_COUNT];   /* push boards only: 0 released, 1 pressed */
    uint32_t completed_ms;
} CANM_Result;

/* Main context only. Init once after MX_CAN1_Init / MX_CAN2_Init.
 * The module owns all three TX mailboxes and FIFO0 on both ports. */
HAL_StatusTypeDef CANM_Init(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2,
                            uint32_t response_ms, uint32_t tx_ms);
/* Application writes commands; StartScan validates and snapshots all arrays.
 * For results, application reads only; feedback/buttons valid only at CANM_OK.
 * All access is from the main context, not ISR or concurrent tasks. */
extern uint8_t CANM_IoCommands[2][CANM_OUTPUT_COUNT];
extern uint8_t CANM_PushLampCommands[2][CANM_PUSH_COUNT];
extern uint8_t CANM_SignalCommands[CANM_SIGNAL_COUNT];
extern CANM_Result CANM_Results[CANM_SLAVE_COUNT];

/* Read only: latest complete response, retained on timeout or TX failure.
 * Initially zero; check CANM_Results[board].status for the latest outcome. */
extern uint8_t CANM_IoFeedback[2][CANM_OUTPUT_COUNT];
extern uint8_t CANM_PushLampFeedback[2][CANM_PUSH_COUNT];
extern uint8_t CANM_PushButtons[2][CANM_PUSH_COUNT];
extern uint8_t CANM_SignalFeedback[CANM_SIGNAL_COUNT];

bool CANM_SetOutputs(uint8_t slave, const uint8_t values[CANM_OUTPUT_COUNT]); /* legacy boards only */
bool CANM_SetCommands(uint8_t slave, const uint8_t *values, uint8_t count);
bool CANM_StartScan(void);
void CANM_Process(void);
/* Alternative to manual StartScan/Process: call every main-loop iteration.
 * Keeps the last completed result per board; false if not ready or commands invalid. */
bool CANM_ProcessContinuous(void);
bool CANM_IsBusy(void);
bool CANM_GetResult(uint8_t slave, CANM_Result *out);
uint32_t CANM_GetErrors(uint8_t port); /* sticky HAL diagnostics; port 1 or 2 */

#endif
