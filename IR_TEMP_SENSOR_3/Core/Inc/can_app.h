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
 * on the fixed strip row (if tire-tracking is off) or a tire-tracked
 * resample (if on) - see mlx_app.c / mlx_strip_calc.h / tire_track.h.
 * Payload per frame: four 2-byte values, big-endian, each encoded
 * as raw = round((temperature_C + 100.0) / 0.1).
 *
 * INCOMING (config changes): ALL settings changes - CAN base address,
 * CAN transmit rate, data post-processing on/off, and CAN bitrate -
 * are sent as ONE unified 8-byte message on the fixed RX_CMD_ID
 * (0x200), and ALL of them require the SAME sustained-confirmation
 * protocol before taking effect: this exact message must arrive
 * repeatedly at roughly 1Hz for at least 10 continuous seconds. A
 * single message, a message that changes partway through the
 * sequence, or a broken ~1Hz cadence all reset the confirmation timer
 * back to zero - see the big comment in can_app.c for the state
 * machine.
 *
 * Payload layout (8 bytes), all multi-byte fields big-endian:
 *   bytes0-1 = magic value, must equal 30000 (0x7530) - a message
 *              with anything else here is not recognized as a
 *              config message at all and is silently ignored, not
 *              even fed into the confirmation timer.
 *   bytes2-3 = new CAN base ID (11-bit, masked on apply)
 *   byte4    = requested CAN output rate code: 1=1Hz 2=2Hz 3=4Hz
 *              4=8Hz 5=16Hz 6=32Hz 7=64Hz. The MLX sensor is then
 *              driven at approximately 2x that rate (up to the device
 *              max) because each result must be built from 2 subpages,
 *              and the CAN transmit cadence stays at the requested
 *              output rate.
 *   byte5    = data post-processing: 0=off (uniform max-pool),
 *              1=on (tire-tracking) - see tire_track.h
 *   byte6    = emissivity, 1-100 representing 0.01-1.00. PARSED AND
 *              STORED but NOT YET applied to the temperature
 *              calculation (still hardcoded at 1.0 in mlx_app.c) -
 *              reserved for future use, per explicit instruction.
 *   byte7    = CAN bitrate code: 1=1Mbit/s 2=500kbit/s 3=250kbit/s
 *              4=100kbit/s
 *
 * DEBUGGING WITHOUT REAL CAN HARDWARE: with CAN_DEBUG_UART_COMMANDS
 * set to 1 (below), type into the same serial terminal, then Enter -
 * fed through the EXACT SAME confirmation state machine a real
 * incoming CAN frame would use:
 *   c <baseid> <freq 1-6> <postproc 0-1> <emiss 1-100> <bitrate 1-4>
 *   e.g. "c 0x150 5 1 100 2" (numbers accept 0x-prefixed hex or plain
 *   decimal). Retype the SAME line roughly once a second for 10
 *   seconds to actually confirm it, same as a real CAN sender would
 *   need to.
 * ---------------------------------------------------------------
 */

#ifndef CAN_APP_H
#define CAN_APP_H

/* Set to 0 to disable the UART debug-command console described
 * above - e.g. once you're done debugging and don't want typed
 * terminal input to be able to affect the device's configuration.
 *
 * Custom PCB (STM32G431): the board has no UART (SWD only), so this
 * defaults to 0. To use the console on a bench rig, configure a USART
 * named huart2 in CubeMX and build with -DCAN_DEBUG_UART_COMMANDS=1. */
#ifndef CAN_DEBUG_UART_COMMANDS
#define CAN_DEBUG_UART_COMMANDS 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Call once, after FDCAN1 (and USART2, if used) are initialized (CubeMX) - or, in
 * simulate mode, no hardware setup is needed at all.
 * Returns 0 on success (matches CAN_HW_Init's convention). */
int CAN_App_Init(void);

/* Call every loop iteration with the latest strip result (typically
 * MLX_App_GetStripResult(), right after MLX_App_Loop()). Internally
 * rate-limited to the configured CAN transmit rate. */
void CAN_App_SendPixelStrip(const float *pixelValues);

/* Call every loop iteration - checks for and handles one incoming
 * config message (real/simulated CAN frame, and/or a typed UART
 * debug command if CAN_DEBUG_UART_COMMANDS is enabled), feeding it
 * through the sustained-confirmation state machine. */
void CAN_App_PollCommands(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_APP_H */
