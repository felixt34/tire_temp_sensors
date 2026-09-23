/*
 * mlx_platform_stm32_hal.c
 * ---------------------------------------------------------------
 * STM32Cube HAL implementation of mlx_platform.h, for the
 * Nucleo-F446RE (STM32F446RE), using FMPI2C1 (Fast Mode Plus I2C1)
 * for 1MHz communication with the sensor.
 *
 * IMPORTANT: FMPI2C is a SEPARATE HAL driver module from regular
 * I2C1/I2C2/I2C3 - different handle type (FMPI2C_HandleTypeDef, not
 * I2C_HandleTypeDef), different function names (HAL_FMPI2C_Mem_Read,
 * not HAL_I2C_Mem_Read), different handle variable name (hfmpi2c1,
 * not hi2c1). This file uses the FMPI2C-specific names throughout -
 * if you ever move the sensor to a regular I2C1/2/3 peripheral
 * instead, every HAL_FMPI2C_* call and the handle type/name need to
 * change back to their plain I2C_* equivalents.
 *
 * Assumes CubeMX has already generated and initialized, before your
 * application code runs:
 *   - FMPI2C1: SCL=PC6, SDA=PC7, handle "hfmpi2c1", Speed Mode set to
 *     Fast Mode Plus, 1000000 Hz.
 *   - USART2: routed through the ST-LINK Virtual COM Port, handle
 *     "huart2" - what MLX_Print() writes to.
 *
 * PULL-UPS: at 1MHz (Fast Mode Plus), the bus needs faster rise times
 * than Standard/Fast Mode - use ~1kohm external pull-ups to 3.3V on
 * PC6/PC7 (not the 4.7k-10k that's fine at lower speeds). CubeMX's
 * GPIO settings for PC6/PC7 may also expose a Fast-Mode-Plus internal
 * pull-up boost option (HAL_FMPI2CEx_EnableFastModePlus() under the
 * hood) - if you enabled that there, CubeMX's own generated
 * MX_FMPI2C1_Init() already calls it, so nothing extra is needed in
 * this file for that.
 * ---------------------------------------------------------------
 */

#include "mlx_platform.h"

#include "stm32f4xx_hal.h"
#include <string.h>
#include <stdio.h>

extern FMPI2C_HandleTypeDef hfmpi2c1;
extern UART_HandleTypeDef huart2;

#define MLX_I2C_HANDLE   (&hfmpi2c1)
#define MLX_UART_HANDLE  (&huart2)
#define MLX_I2C_TIMEOUT  1000  /* ms - generous on purpose: a full 832-word
                                 * EEPROM dump (1664 bytes) still takes some
                                 * time even at 1MHz once protocol overhead
                                 * is included, and a short timeout here can
                                 * cut off a perfectly valid, still-in-progress
                                 * read */
#define MLX_UART_TIMEOUT 100   /* ms */

void MLX_PlatformInit(uint32_t clockHz) {
  /* FMPI2C1's clock speed (1MHz) is set in CubeMX's .ioc file and
   * applied by MX_FMPI2C1_Init() before your application code ever
   * runs - so there's nothing to do here at runtime. Kept as a no-op
   * purely so this function still exists, matching the Arduino
   * version's call signature. */
  (void)clockHz;
}

int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress,
                      uint16_t nMemAddressRead, uint16_t *data) {
  uint16_t nBytes = nMemAddressRead * 2;

  /* Sized to comfortably hold the largest single read the Melexis API
   * actually makes: a full 832-word EEPROM dump (1664 bytes) or a
   * full 834-word RAM frame (1668 bytes) - both requested in ONE
   * call. RAM is not remotely tight on this chip (128KB). */
  static uint8_t buf[2048];
  if (nBytes > sizeof(buf)) return -1;

  HAL_StatusTypeDef status = HAL_FMPI2C_Mem_Read(
      MLX_I2C_HANDLE,
      (uint16_t)(slaveAddr << 1),
      startAddress,
      FMPI2C_MEMADD_SIZE_16BIT,
      buf,
      nBytes,
      MLX_I2C_TIMEOUT);

  if (status != HAL_OK) return -1;

  for (uint16_t i = 0; i < nMemAddressRead; i++) {
    data[i] = ((uint16_t)buf[2 * i] << 8) | buf[2 * i + 1];
  }
  return 0;
}

int MLX90640_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data) {
  uint8_t buf[2] = { (uint8_t)(data >> 8), (uint8_t)(data & 0xFF) };

  HAL_StatusTypeDef status = HAL_FMPI2C_Mem_Write(
      MLX_I2C_HANDLE,
      (uint16_t)(slaveAddr << 1),
      writeAddress,
      FMPI2C_MEMADD_SIZE_16BIT,
      buf,
      2,
      MLX_I2C_TIMEOUT);

  HAL_Delay(5); /* datasheet section 8, NOTE 2: >=5ms after EEPROM write.
                  * (This code path is essentially unused in practice now -
                  * see the EEPROM-safety note in mlx_app.c - but kept
                  * correct in case MLX90640_I2CWrite is ever called
                  * directly for a register write, which is NOT EEPROM
                  * and doesn't strictly need this delay, but it's
                  * harmless to keep uniformly.) */

  uint16_t check = 0;
  if (MLX90640_I2CRead(slaveAddr, writeAddress, 1, &check) != 0) return -1;
  if (check != data) return -2;

  return (status == HAL_OK) ? 0 : -1;
}

void MLX90640_I2CFreqSet(int freq) {
  /* Speed is set once in CubeMX (Fast Mode Plus, 1000000 Hz) rather
   * than changed at runtime - see the note in MLX_PlatformInit(). */
  (void)freq;
}

int MLX90640_I2CGeneralReset(void) {
  uint8_t resetCmd = 0x06;
  HAL_StatusTypeDef status =
      HAL_FMPI2C_Master_Transmit(MLX_I2C_HANDLE, 0x00, &resetCmd, 1, MLX_I2C_TIMEOUT);
  return (status == HAL_OK) ? 0 : -1;
}

void MLX_DelayMs(uint32_t ms) {
  HAL_Delay(ms);
}

uint32_t MLX_GetTickMs(void) {
  return HAL_GetTick();
}

void MLX_Print(const char *s) {
  HAL_UART_Transmit(MLX_UART_HANDLE, (uint8_t *)s, (uint16_t)strlen(s), MLX_UART_TIMEOUT);
}

void MLX_PrintFloat(float v, uint8_t decimals) {
  /* Deliberately NOT using printf's/snprintf's %f here. STM32CubeIDE
   * links against newlib-nano by default, which does not support
   * floating-point formatting unless you add the linker flag
   * "-u _printf_float" in project settings - an easy thing to forget
   * and get silently-blank output from. This avoids that dependency
   * entirely by formatting the float manually using only integer
   * operations. */
  char buf[32];
  int written = 0;

  if (v < 0) {
    buf[written++] = '-';
    v = -v;
  }

  float scale = 1.0f;
  for (uint8_t i = 0; i < decimals; i++) scale *= 10.0f;
  long scaled = (long)(v * scale + 0.5f); /* round to nearest */

  long divisor = (long)scale;
  long intPart = scaled / divisor;
  long fracPart = scaled % divisor;

  written += snprintf(buf + written, sizeof(buf) - written, "%ld", intPart);

  if (decimals > 0) {
    buf[written++] = '.';
    char fracStr[12];
    snprintf(fracStr, sizeof(fracStr), "%ld", fracPart);
    size_t fracLen = strlen(fracStr);
    for (size_t i = fracLen; i < decimals; i++) {
      buf[written++] = '0'; /* zero-pad, e.g. ".5" -> ".05" for 2 decimals */
    }
    written += snprintf(buf + written, sizeof(buf) - written, "%s", fracStr);
  }

  buf[written] = '\0';
  MLX_Print(buf);
}

void MLX_PrintLn(void) {
  MLX_Print("\r\n");
}
