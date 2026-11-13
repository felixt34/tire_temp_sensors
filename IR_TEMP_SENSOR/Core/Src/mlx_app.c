/*
 * mlx_app.c
 * ---------------------------------------------------------------
 * STM32 version of the application logic, ported from the Arduino
 * MLX90640_Portable.ino.
 *
 * PIXEL SELECTION: computes one full row (32 columns), then reduces
 * it to 16 output values by taking the MAX of each adjacent column
 * pair (1&2, 3&4, ... 31&32) - covers the full sensor width at half
 * resolution, and won't miss a hot spot sitting off to one side the
 * way a narrower center-crop or an averaging reduction would.
 *
 * TIMING: subpage reads are paced using MLX_GetTickMs() to measure
 * ACTUAL elapsed time (I2C read + compute), and only delay for
 * whatever's left of the target period - not the full delay added on
 * top of however long the read actually took. That "added on top"
 * bug is why actual achieved refresh rate was landing well under the
 * configured target before this fix.
 *
 * EEPROM SAFETY (datasheet section 8: EEPROM erase/write cycles = 10
 * total, for the device's lifetime):
 *   - MLX90640_DumpEE() is a READ (SPI/I2C READ instruction, 0x03)
 *     of EEPROM addresses 0x2400-0x273F. Reads never wear EEPROM -
 *     only WRITE/erase cycles count against that 10-cycle budget.
 *     This is the only thing that ever touches EEPROM addresses in
 *     this whole project, and it happens exactly once, here, at
 *     startup.
 *   - MLX90640_SetRefreshRate()/SetResolution()/SetChessMode() all
 *     write to "Control register 1" (I2C address 0x800D) per
 *     datasheet section 10.4/Fig. 12 - volatile register space, NOT
 *     EEPROM (a completely separate address range - see the memory
 *     map in datasheet section 10.7/Fig. 10). Registers have no
 *     write-cycle limit.
 *   - Refresh rate is a FIXED compile-time value (MLX_REFRESH_RATE_CODE
 *     below), set once at init and never changed again at runtime.
 * ---------------------------------------------------------------
 */

#include "mlx_app.h"
#include "mlx_platform.h"
#include "MLX90640_API.h"
#include "mlx_strip_calc.h"
#include "tire_track.h"

/* Runtime-changeable (was a compile-time macro): true = tire-tracking
 * (find the hot contiguous region and resample it to 16 outputs - see
 * tire_track.h), false = the old uniform max-pooling of the full
 * 32-column row down to 16, ignoring where any hot region actually
 * is. Changed only via MLX_App_SetTireTrackMode(), which can_app.c
 * calls after its sustained-confirmation check passes (see the big
 * comment there) - never flip this directly from a single incoming
 * CAN message. */
static bool tireTrackEnabled = true;

void MLX_App_SetTireTrackMode(bool enabled) {
  tireTrackEnabled = enabled;
}

#define MLX_I2C_ADDR           0x33 /* datasheet section 8, default address */
#define MLX_RESOLUTION_CODE    2    /* 18-bit */

/* Fixed permanently. Valid values are ONLY 0=0.5Hz 1=1Hz 2=2Hz 3=4Hz
 * 4=8Hz 5=16Hz 6=32Hz 7=64Hz (datasheet Fig. 12) - there is no way to
 * select e.g. "5Hz" specifically, only these discrete rates. */
#define MLX_REFRESH_RATE_CODE  5    /* default 16Hz sensor refresh */

static uint8_t currentSensorRefreshCode = MLX_REFRESH_RATE_CODE;

static uint32_t MLX_SubpagePeriodMs(void) {
  return 2000u / (1u << currentSensorRefreshCode);
}

static uint32_t MLX_SubpageTargetMs(void) {
  uint32_t periodMs = MLX_SubpagePeriodMs();
  return (periodMs * 8u) / 10u;
}

static paramsMLX90640 mlxParams;              /* extracted calibration parameters */
static float rowBuffer[ROW_NUM_PIXELS];       /* all 32 columns, fixed row */
static float stripResult[STRIP_NUM_PIXELS];   /* max-pooled down to 16, deg C */

void MLX_App_SetRefreshRateCode(uint8_t code) {
  if (code > 7) code = 7;
  currentSensorRefreshCode = code;
  if (MLX90640_SetRefreshRate(MLX_I2C_ADDR, code) != 0) {
    MLX_Print("ERROR: MLX refresh-rate register write failed\r\n");
  }
}

int MLX_App_Init(void) {
  MLX_Print("MLX90640 - STM32 init\r\n");

  MLX_PlatformInit(0); /* no-op on STM32 - I2C already configured by CubeMX */
  MLX_DelayMs(80);     /* datasheet 12.2.1: allow POR settle time */

  /* eeData (832 words / 1664 bytes) is only needed right here, once.
   * Local on purpose - this DumpEE call is the ONE necessary EEPROM
   * access this project ever makes - see the EEPROM safety note at
   * the top of this file. */
  uint16_t eeData[832];

  if (MLX90640_DumpEE(MLX_I2C_ADDR, eeData) != 0) {
    MLX_Print("ERROR: EEPROM dump failed\r\n");
    return 0;
  }

  if (MLX90640_ExtractParameters(eeData, &mlxParams) != 0) {
    MLX_Print("ERROR: parameter extraction failed\r\n");
    return 0;
  }

  /* Register writes only (0x800D) - not EEPROM. Called once, here. */
  MLX_App_SetRefreshRateCode(MLX_REFRESH_RATE_CODE);
  MLX90640_SetResolution(MLX_I2C_ADDR, MLX_RESOLUTION_CODE);
  MLX90640_SetChessMode(MLX_I2C_ADDR); /* factory-calibrated default */

  MLX_DelayMs(300); /* datasheet 12.2.1: first valid data settle time */

  MLX_Print("Sensor ready, streaming frames...\r\n");
  return 1;
}

const float *MLX_App_GetStripResult(void) {
  return stripResult;
}

static void printStripCSV(void) {
  for (int i = 0; i < STRIP_NUM_PIXELS; i++) {
    MLX_PrintFloat(stripResult[i], 2);
    if (i != STRIP_NUM_PIXELS - 1) MLX_Print(",");
  }
  MLX_PrintLn();
}

void MLX_App_Loop(void) {
  uint16_t frameData[834]; /* local; only needed while a frame is in flight */

  /* A full thermal frame = both subpages (datasheet section 10.4). */
  for (int subpage = 0; subpage < 2; subpage++) {
    uint32_t subpageStartMs = MLX_GetTickMs();

    if (MLX90640_GetFrameData(MLX_I2C_ADDR, frameData) < 0) {
      MLX_Print("Frame read error, skipping\r\n");
    } else {
      float ta = MLX90640_GetTa(frameData, &mlxParams);

      /* Reflected temperature approximation, datasheet section
       * 11.2.2.9, used when no external reflected-temp sensor is
       * available. */
      float tr = ta - 8.0f;
      float emissivity = 1.0f;

      MLX90640_CalculateTo_Row(frameData, &mlxParams, emissivity, tr, rowBuffer);
    }

    /* PACING FIX: measure how long the read+compute above actually
     * took, and only delay for whatever's left of the target budget -
     * instead of always adding the full delay on top regardless of
     * how long the work took (which was silently roughly doubling
     * the real cycle time versus the configured rate). If the work
     * already took longer than the target, don't delay at all - just
     * move on and try to catch up. */
    uint32_t elapsedMs = MLX_GetTickMs() - subpageStartMs;
    uint32_t targetMs = MLX_SubpageTargetMs();
    if (elapsedMs < targetMs) {
      MLX_DelayMs(targetMs - elapsedMs);
    }
  }

  /* Both subpages are now done, so every column in rowBuffer has been
   * freshly written at least once (chess pattern splits the 32
   * columns across the two subpages). Reduce to 16 outputs. */
  if (tireTrackEnabled) {
    MLX90640_TireTrack(rowBuffer, ROW_NUM_PIXELS, stripResult, STRIP_NUM_PIXELS);
  } else {
    /* Old behavior: uniform max-pool of adjacent pairs across the
     * whole row, regardless of where any hot region is. */
    for (int k = 0; k < STRIP_NUM_PIXELS; k++) {
      float a = rowBuffer[2 * k];
      float b = rowBuffer[2 * k + 1];
      stripResult[k] = (a > b) ? a : b;
    }
  }

  printStripCSV();
}
