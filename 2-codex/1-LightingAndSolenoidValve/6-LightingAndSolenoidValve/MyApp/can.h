/**
 * @file    can.h
 * @brief   Non-blocking CAN1/CAN2 library for STM32F407 (HAL, interrupt based)
 *
 * Protocol (selected once at startup from the "mode" input pin):
 *   mode = 0 : RX IDs 0x100, 0x101 | TX IDs 0x110, 0x111
 *   mode = 1 : RX IDs 0x120, 0x121 | TX IDs 0x130, 0x131
 *
 * Each packet is 12 bytes split into two classic CAN frames:
 *   frame 0 : 8 bytes  (bytes 0..7)
 *   frame 1 : 4 bytes  (bytes 8..11)
 *
 * After both frames are received, the 12-byte packet is applied to the
 * digital outputs, and exactly 10 ms later (HAL_GetTick, non-blocking) the
 * 12-byte answer is transmitted on the SAME CAN bus.
 */
#ifndef CAN_H
#define CAN_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* --------------------------------------------------------------------------
 * Configuration
 * ------------------------------------------------------------------------ */
 
 #ifndef CAN_ID_STANDARD
#define CAN_ID_STANDARD     CAN_ID_STD
#endif

#define CAN_PACKET_LEN            12U
#define CAN_FRAME0_LEN            8U
#define CAN_FRAME1_LEN            4U
#define CAN_TX_DELAY_MS           10U

/* Mode input pin (CubeMX label: mode) */
#ifndef CAN_MODE_GPIO_Port
#define CAN_MODE_GPIO_Port        mode_GPIO_Port
#define CAN_MODE_Pin              mode_Pin
#endif

/* CAN IDs */
#define CAN_MODE0_RX_ID0          0x100U
#define CAN_MODE0_RX_ID1          0x101U
#define CAN_MODE0_TX_ID0          0x110U
#define CAN_MODE0_TX_ID1          0x111U

#define CAN_MODE1_RX_ID0          0x120U
#define CAN_MODE1_RX_ID1          0x121U
#define CAN_MODE1_TX_ID0          0x130U
#define CAN_MODE1_TX_ID1          0x131U

/* CAN2 filter banks start at 14 on STM32F407 (CAN1 owns 0..13). */
#define CAN1_FILTER_BANK_0        0U
#define CAN1_FILTER_BANK_1        1U
#define CAN2_FILTER_BANK_0        14U
#define CAN2_FILTER_BANK_1        15U

/* --------------------------------------------------------------------------
 * Types
 * ------------------------------------------------------------------------ */
typedef enum
{
    CAN_BUS_1 = 0,
    CAN_BUS_2 = 1,
    CAN_BUS_COUNT = 2
} can_bus_t;

typedef enum
{
    CAN_DIR_RX = 0,
    CAN_DIR_TX = 1
} can_dir_t;

/* Called from can_task() context (NOT from ISR) for every RX/TX frame. */
typedef void (*can_event_cb_t)(can_bus_t bus,
                               can_dir_t dir,
                               uint32_t id,
                               const uint8_t *data,
                               uint8_t len);

/* --------------------------------------------------------------------------
 * API
 * ------------------------------------------------------------------------ */
void    can_init(CAN_HandleTypeDef *hcan1,
                 CAN_HandleTypeDef *hcan2,
                 can_event_cb_t event_cb);

/* Call continuously from main loop. Never blocks. */
void    can_task(void);

uint8_t can_get_mode(void);

/* Optional helpers */
bool    can_is_tx_pending(can_bus_t bus);
void    can_get_last_rx(can_bus_t bus, uint8_t out[CAN_PACKET_LEN]);

#endif /* CAN_H */
