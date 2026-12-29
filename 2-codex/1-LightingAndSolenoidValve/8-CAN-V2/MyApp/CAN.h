#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"   /* CubeMX header: brings in the HAL types. */

/* ------------------------------------------------------------------ */
/* Protocol configuration                                              */
/* ------------------------------------------------------------------ */

#define CAN_PROTO_CHANNEL_COUNT     12U   /* outputs / current channels */
#define CAN_PROTO_FRAME_COUNT       2U    /* 2 frames x 6 channels      */
#define CAN_PROTO_BYTES_PER_FRAME   6U    /* command bytes per frame    */
#define CAN_PROTO_DLC               7U    /* 6 data bytes + frame byte  */

/* RX command frame IDs (frame 0, frame 1). */
#define CAN_PROTO_RX_ID_LOW         0x100U
#define CAN_PROTO_RX_ID_HIGH        0x110U
#define CAN_PROTO_RX_ID_BASE_LOW    CAN_PROTO_RX_ID_LOW
#define CAN_PROTO_RX_ID_BASE_HIGH   CAN_PROTO_RX_ID_HIGH

/* TX status frame IDs (frame 0, frame 1). */
#define CAN_PROTO_TX_ID_LOW         0x200U
#define CAN_PROTO_TX_ID_HIGH        0x210U
#define CAN_PROTO_TX_ID_BASE_LOW    CAN_PROTO_TX_ID_LOW
#define CAN_PROTO_TX_ID_BASE_HIGH   CAN_PROTO_TX_ID_HIGH

/* Delay between receiving a command and sending the status reply. */
#define CAN_PROTO_TX_DELAY_MS       10U

/* Status reply byte values. */
#define CAN_PROTO_STATUS_OK         0x01U   /* channel is healthy          */
#define CAN_PROTO_STATUS_SHORT      0x00U   /* short circuit, latched      */

/* Debug logging: 1 = print every CAN event on the console UART,
 * 0 = remove all printf from the module (release build). */
#define CAN_PROTO_DEBUG             1

#define CAN_PROTO_ALL_MASK          0x0FFFU

/* Return values */
typedef enum
{
    CAN_PROTO_OK = 0,
    CAN_PROTO_BAD_ARG,
    CAN_PROTO_NOT_READY,
    CAN_PROTO_HAL_ERROR
} CanProto_Status;

/* ------------------------------------------------------------------ */
/* API                                                                 */
/* ------------------------------------------------------------------ */

/* Initialises both CAN controllers, the RX filters and the frame IDs.
 * The mode pin selects the ID pair (low or high set). */
CanProto_Status CanProto_Init(CAN_HandleTypeDef *hcan1, CAN_HandleTypeDef *hcan2);

/* Non-blocking task, call from the main loop:
 * - applies received command bytes to the outputs (DigitalOutput_SetCommand)
 * - sends the two status frames on the port that received the command,
 *   CAN_PROTO_TX_DELAY_MS after reception (a latched channel reports 0 in
 *   that same reply, on that same port). */
void CanProto_Task(void);

/* 1 when the channel is latched OFF by a short circuit. */
uint8_t CanProto_IsLatched(uint8_t number);

#if (CAN_PROTO_DEBUG)
/* Prints the last raw frame received on each port (call from the main loop,
 * never from an interrupt, e.g. on a button press or every few seconds). */
void CanProto_DebugPrintLastRx(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CAN_PROTOCOL_H */
