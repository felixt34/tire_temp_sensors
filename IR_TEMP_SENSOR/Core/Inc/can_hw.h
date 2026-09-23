/*
 * can_hw.h
 * ---------------------------------------------------------------
 * Replaces mcp2515.h/.c - talks to the STM32F446's integrated bxCAN
 * peripheral (CAN1) + an external TJA1051T-3 transceiver, instead of
 * an MCP2515 over SPI. Same public shape (Init/Send/Poll) as the old
 * driver, so can_app.c barely changed.
 *
 * SIMULATE MODE: while you don't have the TJA1051T-3 wired up yet,
 * leave CAN_SIMULATE set to 1 below. CAN_HW_Send() will PRINT what
 * would have been sent - address, payload, and timing - over the
 * same serial terminal you're already using, instead of touching the
 * CAN1 peripheral. Nothing above this layer (can_app.c, mlx_app.c)
 * needs to know or care which mode is active.
 * ---------------------------------------------------------------
 */

#ifndef CAN_HW_H
#define CAN_HW_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 1 = simulate (print instead of transmit, no transceiver needed).
 * 0 = real hardware (requires CAN1 configured in CubeMX and the
 *     TJA1051T-3 wired up: CAN1_TX(PA12)->TXD, CAN1_RX(PA11)->RXD,
 *     transceiver VCC/GND, and CANH/CANL out to the bus with a 120ohm
 *     termination resistor at each end of the bus).
 * Flip this one line when the transceiver arrives - nothing else in
 * the project needs to change. */
#define CAN_SIMULATE 1

/* Real mode: configures CAN1 (accept-all filter, matching the
 * "software does the real filtering" approach used throughout this
 * project) and starts it.
 * Simulate mode: just prints a one-line notice.
 * Returns 0 on success either way. */
int CAN_HW_Init(void);

/* Sends a standard (11-bit ID) CAN frame. len is clamped to 8.
 * Real mode: queues it via HAL_CAN_AddTxMessage (fire-and-forget -
 * the peripheral handles bus arbitration/retransmission in hardware).
 * Simulate mode: prints ID, payload bytes (hex), an absolute
 * timestamp, and the interval since the last simulated send - so you
 * can directly read off your achieved send rate without doing any
 * math on the printed values yourself.
 * Returns true on success. */
bool CAN_HW_Send(uint16_t stdId, const uint8_t *data, uint8_t len);

/* Non-blocking receive check.
 * Real mode: checks CAN1's RX FIFO0.
 * Simulate mode: always returns false - there's no real bus to
 * receive from without the transceiver connected, so incoming CAN
 * commands genuinely can't be tested until then. */
bool CAN_HW_Poll(uint16_t *stdId, uint8_t *data, uint8_t *len);

#ifdef __cplusplus
}
#endif

#endif /* CAN_HW_H */
