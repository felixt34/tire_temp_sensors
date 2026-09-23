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

#ifdef __cplusplus
}
#endif

#endif /* MLX_APP_H */
