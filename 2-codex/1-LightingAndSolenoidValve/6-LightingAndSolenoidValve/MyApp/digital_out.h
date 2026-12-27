/**
 * @file    digital_out.h
 * @brief   12 digital outputs controlled by CAN bytes, with short-circuit latch.
 *
 * Each channel has:
 *   - a desired state received over CAN (0 or 1)
 *   - a latched fault flag set by current_sense on short circuit
 *
 * Fault latch is cleared ONLY when a CAN byte 0 is received for that channel.
 * While the fault is latched the output is LOW and the CAN TX byte is 0.
 */
#ifndef DIGITAL_OUT_H
#define DIGITAL_OUT_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define DIGITAL_OUT_COUNT   12U

void    digital_out_init(void);

/* Apply a complete 12-byte CAN RX packet (values 0/1). */
void    digital_out_apply_rx(const uint8_t rx[DIGITAL_OUT_COUNT]);

/* Called by current_sense: latch short-circuit, force pin LOW immediately. */
void    digital_out_report_short(uint8_t index);

/* Byte to send back on CAN: 0 if fault latched or desired state is 0. */
uint8_t digital_out_tx_byte(uint8_t index);

uint8_t digital_out_get_state(uint8_t index);
bool    digital_out_is_faulted(uint8_t index);

#endif /* DIGITAL_OUT_H */
