/*
 * mlx_platform_stm32_hal.c
 * ---------------------------------------------------------------
 * STM32Cube HAL implementation of mlx_platform.h for the custom PCB
 * (STM32G431KBT3), using the regular I2C3 peripheral in Fast-mode Plus
 * (1MHz) to talk to the MLX90640.
 *
 * Assumes CubeMX has already generated and initialized, before your
 * application code runs:
 *   - I2C3: SCL=PA8, SDA=PB5, handle "hi2c3", Speed Mode Fast Mode
 *     Plus (1MHz), analog filter on, Fast Mode Plus drive enabled.
 *   (The Nucleo-F446 version of this file used FMPI2C1/hfmpi2c1 with
 *   HAL_FMPI2C_* calls; on the G4 the plain I2C driver supports
 *   Fast-mode Plus, so the calls are the ordinary HAL_I2C_* ones.)
 *
 * CONSOLE OUTPUT: this PCB has no UART (2-wire SWD only), so MLX_Print
 * is selectable at build time with MLX_LOG_BACKEND:
 *   0 = off. MLX_Print/PrintFloat/PrintLn do nothing (default; zero
 *       cost, nothing above this layer needs to change).
 *   1 = RAM ring buffer. Text is stored in mlx_log_buf[] and can be
 *       read in the debugger (Live Expressions / Memory view); no
 *       extra hardware needed. mlx_log_head is the next write index.
 *   2 = UART "huart2", the same behaviour as on the Nucleo. Needs a
 *       USART configured in CubeMX and wired to a USB-serial adapter.
 *
 * PULL-UPS: at 1MHz the bus needs ~1.2-1.5kohm pull-ups to 3.3V (they
 * are on the main board, 1.21kohm). Keep the sensor cable short.
 * ---------------------------------------------------------------
 */

#include "mlx_platform.h"

#include "stm32g4xx_hal.h"
#include <string.h>
#include <stdio.h>

#ifndef MLX_LOG_BACKEND
#define MLX_LOG_BACKEND 0
#endif

extern I2C_HandleTypeDef hi2c3;
#define MLX_I2C_HANDLE   (&hi2c3)

#if MLX_LOG_BACKEND == 2
extern UART_HandleTypeDef huart2;
#define MLX_UART_HANDLE  (&huart2)
#define MLX_UART_TIMEOUT 100   /* ms */
#endif

#define MLX_I2C_TIMEOUT  1000  /* ms - generous on purpose: a full 832-word
                                 * EEPROM dump (1664 bytes) still takes some
                                 * time even at 1MHz once protocol overhead
                                 * is included, and a short timeout here can
                                 * cut off a perfectly valid, still-in-progress
                                 * read */

#if MLX_LOG_BACKEND == 1
#define MLX_LOG_BUF_SIZE 1024u
volatile char mlx_log_buf[MLX_LOG_BUF_SIZE];
volatile uint32_t mlx_log_head = 0;
#endif

void MLX_PlatformInit(uint32_t clockHz) {
  /* I2C3's clock speed (1MHz) is set in CubeMX's .ioc file and applied
   * by MX_I2C3_Init() before your application code ever runs - so
   * there's nothing to do here at runtime. Kept as a no-op purely so
   * this function still exists, matching the Arduino version's call
   * signature. */
  (void)clockHz;
}

int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress,
                      uint16_t nMemAddressRead, uint16_t *data) {
  uint16_t nBytes = nMemAddressRead * 2;

  /* Sized to comfortably hold the largest single read the Melexis API
   * actually makes: a full 832-word EEPROM dump (1664 bytes) or a
   * full 834-word RAM frame (1668 bytes) - both requested in ONE
   * call. 1668 bytes fits with room to spare in the G431's 32KB RAM. */
  static uint8_t buf[1672];
  if (nBytes > sizeof(buf)) return -1;

  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
      MLX_I2C_HANDLE,
      (uint16_t)(slaveAddr << 1),
      startAddress,
      I2C_MEMADD_SIZE_16BIT,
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

  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
      MLX_I2C_HANDLE,
      (uint16_t)(slaveAddr << 1),
      writeAddress,
      I2C_MEMADD_SIZE_16BIT,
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
      HAL_I2C_Master_Transmit(MLX_I2C_HANDLE, 0x00, &resetCmd, 1, MLX_I2C_TIMEOUT);
  return (status == HAL_OK) ? 0 : -1;
}

void MLX_DelayMs(uint32_t ms) {
  HAL_Delay(ms);
}

uint32_t MLX_GetTickMs(void) {
  return HAL_GetTick();
}

void MLX_Print(const char *s) {
#if MLX_LOG_BACKEND == 1
  uint32_t head = mlx_log_head;
  while (*s) {
    mlx_log_buf[head] = *s++;
    head = (head + 1u) % MLX_LOG_BUF_SIZE;
  }
  mlx_log_head = head;
#elif MLX_LOG_BACKEND == 2
  HAL_UART_Transmit(MLX_UART_HANDLE, (uint8_t *)s, (uint16_t)strlen(s), MLX_UART_TIMEOUT);
#else
  (void)s; /* no console on this build */
#endif
}

void MLX_PrintFloat(float v, uint8_t decimals) {
#if MLX_LOG_BACKEND == 0
  (void)v;
  (void)decimals;
  return; /* console off: skip the formatting work entirely */
#endif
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
