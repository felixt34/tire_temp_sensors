/*
 * mlx_platform.h
 * ---------------------------------------------------------------
 * Hardware abstraction layer for the MLX90640 driver.
 *
 * This is the ONLY file whose implementation changes when you move
 * from Arduino Mega to STM32. The Melexis MLX90640_API.c (unmodified,
 * downloaded from github.com/melexis/mlx90640-library) calls the four
 * MLX90640_I2C* functions declared here. Your application code should
 * also avoid calling Wire.h / HAL_I2C_* directly — go through this
 * header (or the Melexis API) instead.
 *
 * Provide ONE .c/.cpp file that implements this header per platform:
 *   mlx_platform_arduino.cpp   -> for Arduino (Uno/Mega/STM32duino)
 *   mlx_platform_stm32_hal.c   -> for STM32Cube HAL projects
 * Only ever compile ONE of these into a given build.
 * ---------------------------------------------------------------
 */

#ifndef MLX_PLATFORM_H
#define MLX_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Required by Melexis MLX90640_API.c (do not rename) -------- */

/* Read nMemAddressRead 16-bit words starting at startAddress into data[].
 * Return 0 on success, negative on error. */
int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress,
                      uint16_t nMemAddressRead, uint16_t *data);

/* Write one 16-bit word to writeAddress.
 * Return 0 on success, negative on error. */
int MLX90640_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data);

/* Change the I2C bus clock speed (Hz). */
void MLX90640_I2CFreqSet(int freq);

/* Issue an I2C general-call reset (address 0x00, command 0x06).
 * Return 0 on success, negative on error. */
int MLX90640_I2CGeneralReset(void);

/* ---- Extra helpers used by your own application code ----------- */

/* One-time bus init at the given clock speed (Hz). Call once in setup(). */
void MLX_PlatformInit(uint32_t clockHz);

/* Blocking millisecond delay, so app code isn't tied to delay()/HAL_Delay(). */
void MLX_DelayMs(uint32_t ms);

/* Milliseconds since boot/start - used for measuring actual elapsed
 * time (e.g. to pace subpage reads correctly by accounting for how
 * long the I2C read+compute itself took, rather than blindly adding
 * a fixed delay on top of it). Wraps around eventually (~49 days on
 * a 32-bit ms counter) - fine for elapsed-time subtraction as long as
 * you don't compare across a wraparound, which none of our usages do. */
uint32_t MLX_GetTickMs(void);

/* Print helpers so your app code isn't tied to Serial.print / printf.
 * Implement trivially with Serial on Arduino, with your UART/ITM/RTT
 * on STM32. */
void MLX_Print(const char *s);
void MLX_PrintFloat(float v, uint8_t decimals);
void MLX_PrintLn(void);

#ifdef __cplusplus
}
#endif

#endif /* MLX_PLATFORM_H */
