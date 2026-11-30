/*
 * can_app.c
 * See can_app.h for the wire-format and debug-console documentation.
 * ---------------------------------------------------------------
 */

#include "can_app.h"
#include "can_hw.h"
#include "mlx_app.h"
#include "mlx_platform.h"
#include "mlx_strip_calc.h" /* for STRIP_NUM_PIXELS */
#include "flash_settings.h" /* for deferring the CAN bitrate change to next boot */
#include "stm32g4xx_hal.h"  /* for HAL_GetTick(), and (debug console only) HAL_UART_Receive */
#include <string.h>
#include <stdbool.h>
#include <stdlib.h> /* for strtoul, used by the UART debug console only */

#if CAN_DEBUG_UART_COMMANDS
extern UART_HandleTypeDef huart2; /* only exists if a UART is configured in CubeMX */
#endif

/* Outgoing pixel-data base ID - confirmed-changeable via the unified
 * config message below. Group g (of 4 pixels) is sent on
 * (txBaseId + g), g = 0..3. */
static uint16_t txBaseId = 0x100;

/* Requested MLX/CAN refresh rate, in ms. This is the live cadence used
 * to pace both the sensor reads and the outgoing CAN frames. */
static uint32_t canTxIntervalMs = 62;
static uint32_t lastCanTxMs = 0;

/* Incoming config ID follows the current sensor base ID so a setup
 * message is sent to the same CAN base address as the sensor itself. */
static uint16_t rxCmdId = 0x100;

/* ---------------------------------------------------------------
 * UNIFIED CONFIG MESSAGE - see can_app.h for the full byte layout.
 * ALL settings changes (CAN base ID, CAN transmit rate, data
 * post-processing, CAN bitrate) are bundled into ONE 8-byte message,
 * and ALL of them require this SAME message to arrive unchanged at
 * roughly 1Hz for at least 10 continuous seconds before ANYTHING in
 * it is applied - this is a single atomic "commit new config"
 * transaction, not four independent per-field confirmations. Emissivity
 * is parsed/stored as part of this same message but NOT YET applied
 * to the temperature calculation (see mlx_app.c) - reserved for future
 * use per explicit instruction.
 *
 * Resets to zero (starts the 10s window over) if:
 *   - the message content changes at all (any of the 6 meaningful
 *     bytes differs from what was previously being confirmed)
 *   - the gap since the last matching message falls outside the
 *     acceptable ~1Hz window (too fast, too slow, or a dropout)
 * --------------------------------------------------------------- */

#define CONFIG_MAGIC          30000u  /* bytes0-1 must equal this or the
                                        * message isn't recognized at all */
#define CONFIG_CONFIRM_MS     10000u  /* required sustained duration */
#define CONFIG_BEAT_MIN_MS      500u  /* fastest acceptable gap (~1Hz tolerance) */
#define CONFIG_BEAT_MAX_MS     1500u  /* slowest acceptable gap before it's a dropout */

typedef struct {
  uint16_t canBaseId;
  uint8_t  sampleFreqCode;   /* 1=1Hz 2=2Hz 3=4Hz 4=8Hz 5=16Hz 6=32Hz - live MLX + CAN cadence */
  uint8_t  postProcessing;   /* 0=off 1=on (tire-tracking) */
  uint8_t  emissivityRaw;    /* 1-100 -> 0.01-1.00, stored but not yet applied */
  uint8_t  canBitrateCode;   /* 1=1Mbit/s 2=500k 3=250k 4=100k */
} PendingConfig;

/* Requested CAN output rate codes (1..7) -> interval in ms.
 * The MLX sensor itself must run at approximately double that rate
 * because each new result requires two subpages to be captured before
 * the code can emit the CAN frame. */
static const uint16_t sampleFreqIntervalMs[7] = { 1000, 500, 250, 125, 62, 31, 15 };

static uint8_t sensorRefreshCodeFromRequested(uint8_t requestedCode) {
  if (requestedCode < 1) requestedCode = 1;
  if (requestedCode > 7) requestedCode = 7;
  if (requestedCode == 7) return 7; /* max sensor rate */
  return requestedCode + 1;
}

static bool pendingHasValue = false;
static PendingConfig pendingConfig;
static uint32_t seqStartMs = 0;
static uint32_t lastBeatMs = 0;
static bool confirmedPrinted = false;

int CAN_App_Init(void) {
  int status = CAN_HW_Init();
  if (status != 0) {
    MLX_Print("ERROR: CAN_HW_Init failed\r\n");
  }

  FlashSettings_Config stored = {0};
  if (FlashSettings_ReadConfig(&stored)) {
    txBaseId = stored.canBaseId & 0x7FF;
    rxCmdId = txBaseId;
    uint8_t rateCode = stored.refreshRateCode;
    if (rateCode < 1) rateCode = 1;
    if (rateCode > 7) rateCode = 7;
    canTxIntervalMs = sampleFreqIntervalMs[rateCode - 1];
    MLX_App_SetRefreshRateCode(sensorRefreshCodeFromRequested(rateCode));
    MLX_App_SetTireTrackMode(stored.postProcessing != 0);
    if (!CAN_HW_SetBitrate(stored.canBitrateCode)) {
      MLX_Print("CAN: startup bitrate restore rejected by hardware layer\r\n");
    }
    MLX_Print("CAN: restored persisted config from flash\r\n");
  }

  return status;
}

/* raw = round((tempC + 100.0) / 0.1) = round((tempC + 100.0) * 10.0),
 * clamped to a valid uint16_t range. See can_app.h for the full
 * gain/offset documentation. */
static uint16_t encodeTemp(float tempC) {
  float scaled = (tempC + 100.0f) * 10.0f;
  if (scaled < 0.0f) scaled = 0.0f;
  if (scaled > 65535.0f) scaled = 65535.0f;
  return (uint16_t)(scaled + 0.5f); /* round to nearest */
}

void CAN_App_SendPixelStrip(const float *pixelValues) {
  uint32_t nowMs = HAL_GetTick();
  if ((nowMs - lastCanTxMs) < canTxIntervalMs) {
    return; /* not due yet - CAN tx rate is decoupled from sensor read rate */
  }
  lastCanTxMs = nowMs;

  for (int g = 0; g < STRIP_NUM_PIXELS / 4; g++) {
    uint8_t payload[8];

    for (int k = 0; k < 4; k++) {
      uint16_t raw = encodeTemp(pixelValues[g * 4 + k]);
      payload[k * 2 + 0] = (uint8_t)((raw >> 8) & 0xFF);  /* high byte first */
      payload[k * 2 + 1] = (uint8_t)(raw & 0xFF);
    }

    uint16_t frameId = (uint16_t)((txBaseId + g) & 0x7FF);
    CAN_HW_Send(frameId, payload, 8);
  }
}

static bool configsEqual(const PendingConfig *a, const PendingConfig *b) {
  return a->canBaseId == b->canBaseId &&
         a->sampleFreqCode == b->sampleFreqCode &&
         a->postProcessing == b->postProcessing &&
         a->emissivityRaw == b->emissivityRaw &&
         a->canBitrateCode == b->canBitrateCode;
}

/* Actually applies a confirmed config. The CAN bitrate is switched
 * immediately after confirmation so the sensor and its sender can
 * continue speaking on the new bus rate; the value is also stored in
 * flash so it survives any power cycle. */
static void applyConfig(const PendingConfig *cfg) {
  txBaseId = cfg->canBaseId & 0x7FF; /* standard CAN ID is 11 bits */
  rxCmdId = txBaseId;

  uint8_t freqIdx = cfg->sampleFreqCode;
  if (freqIdx < 1) freqIdx = 1;
  if (freqIdx > 7) freqIdx = 7;
  canTxIntervalMs = sampleFreqIntervalMs[freqIdx - 1];
  MLX_App_SetRefreshRateCode(sensorRefreshCodeFromRequested(freqIdx));
  MLX_App_SetTireTrackMode(cfg->postProcessing != 0);

  /* cfg->emissivityRaw is stored for persistence and future use, but
   * the temperature calculation currently still uses the fixed 1.0
   * emissivity in mlx_app.c. */

  FlashSettings_Config persisted = {
    .canBaseId = txBaseId,
    .refreshRateCode = freqIdx,
    .postProcessing = (uint8_t)(cfg->postProcessing != 0),
    .emissivityRaw = cfg->emissivityRaw,
    .canBitrateCode = cfg->canBitrateCode,
  };

  if (FlashSettings_StoreConfig(&persisted)) {
    MLX_Print("CAN: config CONFIRMED and persisted to flash - refresh rate, CAN ID, post-processing, emissivity, and bitrate all survive a power cycle\r\n");
  } else {
    MLX_Print("CAN: config CONFIRMED and applied, but persisting it to flash FAILED - it will NOT survive a restart\r\n");
  }

  if (!CAN_HW_SetBitrate(cfg->canBitrateCode)) {
    MLX_Print("CAN: confirmed bitrate change was rejected by the hardware layer\r\n");
  }
}

/* Called once per received config message (real CAN, simulated CAN,
 * or an injected UART debug line - all funnel through here). data
 * must be the full 8-byte payload. */
static void handleConfigMessage(const uint8_t *data, uint8_t len) {
  if (len < 8) return; /* incomplete message, not recognized */

  uint16_t magic = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
  if (magic != CONFIG_MAGIC) return; /* not our message format at all -
                                       * ignored, doesn't touch the
                                       * confirmation timer either way */

  PendingConfig requested;
  requested.canBaseId      = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
  requested.sampleFreqCode = data[4];
  requested.postProcessing = data[5];
  requested.emissivityRaw  = data[6];
  requested.canBitrateCode = data[7];

  uint32_t nowMs = HAL_GetTick();

  if (!pendingHasValue || !configsEqual(&pendingConfig, &requested)) {
    /* First message ever, or the content changed from whatever was
     * previously being confirmed - (re)start from scratch. */
    pendingHasValue = true;
    pendingConfig = requested;
    seqStartMs = nowMs;
    lastBeatMs = nowMs;
    confirmedPrinted = false;
    return;
  }

  /* Same content as the in-progress sequence - check the gap since
   * the last matching message actually looks like ~1Hz. */
  uint32_t gapMs = nowMs - lastBeatMs;
  if (gapMs < CONFIG_BEAT_MIN_MS || gapMs > CONFIG_BEAT_MAX_MS) {
    seqStartMs = nowMs;
    lastBeatMs = nowMs;
    confirmedPrinted = false;
    return;
  }

  lastBeatMs = nowMs;

  if (!confirmedPrinted && (nowMs - seqStartMs) >= CONFIG_CONFIRM_MS) {
    applyConfig(&pendingConfig);
    confirmedPrinted = true; /* avoid re-applying/re-printing every subsequent beat */
  }
}

/* --- UART debug console: type a config line to exercise
 * handleConfigMessage() without needing real CAN frames at all --- */
#if CAN_DEBUG_UART_COMMANDS

#define DEBUG_LINE_BUF_LEN 40
static char debugLineBuf[DEBUG_LINE_BUF_LEN];
static uint8_t debugLineLen = 0;

static void parseDebugLine(const char *line) {
  if (line[0] != 'c') {
    MLX_Print("DEBUG: unrecognized - use 'c <baseid> <freq1-6> <postproc0-1> <emiss1-100> <bitrate1-4>'\r\n");
    return;
  }

  char *p = (char *)line + 1;
  unsigned long baseId   = strtoul(p, &p, 0); /* accepts 0x-prefixed hex or decimal */
  unsigned long freq     = strtoul(p, &p, 0);
  unsigned long postProc = strtoul(p, &p, 0);
  unsigned long emiss    = strtoul(p, &p, 0);
  unsigned long bitrate  = strtoul(p, &p, 0);

  uint8_t data[8];
  data[0] = (uint8_t)(CONFIG_MAGIC >> 8);
  data[1] = (uint8_t)(CONFIG_MAGIC & 0xFF);
  data[2] = (uint8_t)(baseId >> 8);
  data[3] = (uint8_t)(baseId & 0xFF);
  data[4] = (uint8_t)freq;
  data[5] = (uint8_t)postProc;
  data[6] = (uint8_t)emiss;
  data[7] = (uint8_t)bitrate;

  MLX_Print("DEBUG: injecting config beat - repeat this SAME line every ~1s for 10s to confirm\r\n");
  handleConfigMessage(data, 8);
}

/* Reads at most one byte per call (non-blocking) so this can be
 * polled every loop iteration without ever stalling the sensor/CAN
 * side. A full typed line simply accumulates across several calls. */
static void debugConsolePoll(void) {
  if (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) return;

  uint8_t ch;
  if (HAL_UART_Receive(&huart2, &ch, 1, 10) != HAL_OK) return;

  if (ch == '\r' || ch == '\n') {
    if (debugLineLen > 0) {
      debugLineBuf[debugLineLen] = '\0';
      parseDebugLine(debugLineBuf);
      debugLineLen = 0;
    }
    return;
  }

  if (debugLineLen < DEBUG_LINE_BUF_LEN - 1) {
    debugLineBuf[debugLineLen++] = (char)ch;
  }
}

#endif /* CAN_DEBUG_UART_COMMANDS */

void CAN_App_PollCommands(void) {
#if CAN_DEBUG_UART_COMMANDS
  debugConsolePoll();
#endif

  uint16_t id;
  uint8_t data[8];
  uint8_t len;

  if (CAN_HW_Poll(&id, data, &len)) {
    if (id == rxCmdId) {
      handleConfigMessage(data, len);
    }
    /* Anything else on the bus is silently ignored - hardware
     * filtering is off (see can_hw.c), so this check IS the
     * filtering. */
  }
}
