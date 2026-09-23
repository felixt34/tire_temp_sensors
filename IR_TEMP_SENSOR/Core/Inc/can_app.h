/*
 * can_app.h
 * ---------------------------------------------------------------
 * Ties the CAN hardware layer (can_hw.h - either real CAN1/TJA1051T-3
 * or print-only simulate mode) to the MLX90640 application.
 *
 * OUTGOING (pixel data): pixels are sent 4-at-a-time, one CAN frame
 * per group of 4, filling all 8 payload bytes:
 *   group g's ID = txBaseId + g   (g = 0..3, so IDs span
 *                                  txBaseId+0 .. txBaseId+3)
 * Each of the 16 output values is the MAX of an adjacent column pair
 * on the fixed strip row (output index k = max of columns 2k+1 and
 * 2k+2, 1-indexed) - covers the sensor's full 32-column width at half
 * resolution, rather than a narrower single-column crop. See
 * mlx_app.c / mlx_strip_calc.h for the actual computation.
 * Group g carries output indices [4g, 4g+1, 4g+2, 4g+3].
 * Payload layout (8 bytes) per frame - four 2-byte values, in strip
 * order, each little-endian (low byte first):
 *   bytes0-1 = pixel 4g+0's encoded temperature
 *   bytes2-3 = pixel 4g+1's encoded temperature
 *   bytes4-5 = pixel 4g+2's encoded temperature
 *   bytes6-7 = pixel 4g+3's encoded temperature
 * Each encoded temperature is a 16-bit unsigned integer:
 *   raw = round((temperature_C + 100.0) / 0.1)
 *   i.e. offset = -100C, gain = 0.1C per count
 *   (covers the sensor's full -40C..+300C target range with margin,
 *   see datasheet section 1)
 * There is no more room in the payload for row/column bytes - pixel
 * identity is now determined purely by which CAN ID the frame
 * arrived on (see the group->pixel mapping above), so your logger's
 * config needs to know that mapping rather than reading it in-band.
 *
 * CAN TRANSMIT RATE vs SENSOR READ RATE - these are now DECOUPLED:
 * the sensor is always read at a fixed 16Hz (see mlx_app.c) to avoid
 * ever reconfiguring it after initial setup. How often results
 * actually get SENT over CAN is separately, independently
 * configurable via CMD_SET_CAN_TX_RATE below - this only affects
 * local STM32-side timing (a delay check before sending), and never
 * touches the sensor or its EEPROM/registers at all, so it's free to
 * change as often as you like.
 *
 * INCOMING (commands): listened for on a FIXED id, RX_CMD_ID (0x200)
 * - deliberately separate from the configurable txBaseId range, so
 * you can never accidentally command the device to stop listening to
 * its own logger.
 * Payload layout:
 *   byte0 = opcode (see CMD_* in can_app.c)
 *   byte1.. = opcode-specific parameters
 *
 * DEBUGGING THE INCOMING-COMMAND LOGIC WITHOUT REAL CAN HARDWARE:
 * with CAN_DEBUG_UART_COMMANDS set to 1 (below), type directly into
 * the same serial terminal you're already watching, then press Enter
 * - this is parsed and fed through the EXACT SAME handleCommand()
 * function a real incoming CAN frame would use:
 *   r<0-5>          e.g. "r3"   -> CMD_SET_CAN_TX_RATE (CAN output
 *                                  rate only - NOT the sensor's fixed
 *                                  16Hz read rate)
 *   t<3 hex digits> e.g. "t150" -> CMD_SET_TX_ID (sets txBaseId to
 *                                  0x150, so this group's IDs become
 *                                  0x150-0x153)
 * ---------------------------------------------------------------
 */

#ifndef CAN_APP_H
#define CAN_APP_H

/* Set to 0 to disable the UART debug-command console described
 * above - e.g. once you're done debugging and don't want typed
 * terminal input to be able to affect the device's configuration. */
#define CAN_DEBUG_UART_COMMANDS 1

#ifdef __cplusplus
extern "C" {
#endif

/* Call once, after CAN1/USART2 are initialized (CubeMX) - or, in
 * simulate mode, no hardware setup is needed at all.
 * Returns 0 on success (matches CAN_HW_Init's convention). */
int CAN_App_Init(void);

/* Call every loop iteration with the latest strip result (typically
 * MLX_App_GetStripResult(), right after MLX_App_Loop()). Internally
 * rate-limited to the configured CAN transmit rate - most calls will
 * be no-ops that just check "is it time yet", which is intentional
 * and cheap. */
void CAN_App_SendPixelStrip(const float *pixelValues);

/* Call every loop iteration - checks for and handles one incoming
 * command (real/simulated CAN frame, and/or a typed UART debug
 * command if CAN_DEBUG_UART_COMMANDS is enabled). */
void CAN_App_PollCommands(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_APP_H */
