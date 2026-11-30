/*
 * can_hw.h
 * ---------------------------------------------------------------
 * Talks to the STM32G431's integrated FDCAN1 peripheral (used in
 * classic CAN mode) + an external TJA1051T-3 transceiver. (The Nucleo-
 * F446 version drove bxCAN; the public API below is identical.) Same public shape (Init/Send/Poll) as the old
 * driver, so can_app.c barely changed.
 *
 * SIMULATE MODE: while you don't have the TJA1051T-3 wired up yet,
 * leave CAN_SIMULATE set to 1 below. CAN_HW_Send() will PRINT what
 * would have been sent - address, payload, and timing - over the
 * same serial terminal you're already using, instead of touching the
 * FDCAN peripheral. Nothing above this layer (can_app.c, mlx_app.c)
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
 * 0 = real hardware (requires FDCAN1 configured in CubeMX and the
 *     TJA1051T-3 wired up: FDCAN1_TX(PA12)->TXD, FDCAN1_RX(PA11)->RXD,
 *     transceiver VCC/GND, and CANH/CANL out to the bus; the bus needs a
 *     120ohm termination at each END of the bus, which this board
 *     does not fit - it is meant to sit mid-bus).
 * Flip this one line when the transceiver arrives - nothing else in
 * the project needs to change. */
#define CAN_SIMULATE 0

/* Real mode: configures FDCAN1 (accept-all filter, matching the
 * "software does the real filtering" approach used throughout this
 * project) and starts it.
 * Simulate mode: just prints a one-line notice.
 * Returns 0 on success either way. */
int CAN_HW_Init(void);

/* Sends a standard (11-bit ID) CAN frame. len is clamped to 8.
 * Real mode: queues it via HAL_FDCAN_AddMessageToTxFifoQ (fire-and-forget -
 * the peripheral handles bus arbitration/retransmission in hardware).
 * Simulate mode: prints ID, payload bytes (hex), an absolute
 * timestamp, and the interval since the last simulated send - so you
 * can directly read off your achieved send rate without doing any
 * math on the printed values yourself.
 * Returns true on success. */
bool CAN_HW_Send(uint16_t stdId, const uint8_t *data, uint8_t len);

/* Non-blocking receive check.
 * Real mode: checks FDCAN1's RX FIFO0.
 * Simulate mode: always returns false - there's no real bus to
 * receive from without the transceiver connected, so incoming CAN
 * commands genuinely can't be tested until then. */
bool CAN_HW_Poll(uint16_t *stdId, uint8_t *data, uint8_t *len);

/* Switches the CAN bus bitrate: 1=1Mbit/s 2=500kbit/s 3=250kbit/s
 * 4=100kbit/s (matches can_app.h's CMD byte7 encoding exactly, so
 * can_app.c can pass the received code straight through).
 * Real mode: re-initializes FDCAN1 with new bit-timing values, derived
 * from the FDCAN kernel clock (exact for 1M/500k/250k/100k).
 * Simulate mode: prints what bitrate would have been applied.
 * Returns true on success, false on an invalid code or (real mode)
 * a HAL re-init failure or a clock with no exact timing. */
bool CAN_HW_SetBitrate(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif /* CAN_HW_H */
