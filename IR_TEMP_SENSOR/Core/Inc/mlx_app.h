/*
 * mlx_app.h
 * ---------------------------------------------------------------
 * STM32 version of the application logic - equivalent to what
 * setup()/loop() did in MLX90640_Portable.ino, exposed as two plain
 * functions since STM32 main.c doesn't have that Arduino structure.
 * ---------------------------------------------------------------
 */

#ifndef MLX_APP_H
#define MLX_APP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Call once, from main.c, AFTER all the MX_..._Init() calls CubeMX
 * generated (I2C and USART2 must already be initialized).
 * Returns 1 on success, 0 on failure (prints an error via MLX_Print
 * either way, so check your serial terminal if this returns 0). */
int MLX_App_Init(void);

/* Call repeatedly from your main while(1) loop. Reads one full frame
 * (both subpages) and prints the 16-pixel strip as a CSV line. */
void MLX_App_Loop(void);

/* Read-only access to the most recently computed 16-pixel strip
 * result (updated once per MLX_App_Loop() call). Returned pointer is
 * to internal storage - copy out anything you need to keep. */
const float *MLX_App_GetStripResult(void);

/* Switches between tire-tracking (true, the default) and the old
 * uniform max-pooling (false) reduction of the 32-column row down to
 * 16 outputs - see tire_track.h. Intended to be called only after the
 * CAN-side sustained-confirmation check in can_app.c has passed, not
 * directly from a single incoming command - see the big comment in
 * can_app.c for why. */
void MLX_App_SetTireTrackMode(bool enabled);

/* Writes the MLX refresh-rate code into the live control register only.
 * This updates the volatile register1 field and does not alter MLX
 * EEPROM data. */
void MLX_App_SetRefreshRateCode(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif /* MLX_APP_H */
