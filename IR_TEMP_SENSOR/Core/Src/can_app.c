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
#include "stm32f4xx_hal.h"  /* for HAL_GetTick(), HAL_UART_Receive/__HAL_UART_GET_FLAG */
#include <string.h>
#include <stdbool.h>
#include <stdlib.h> /* for strtoul, used by the UART debug console only */

extern UART_HandleTypeDef huart2;

/* Outgoing pixel-data base ID - confirmed-changeable via the unified
 * config message below. Group g (of 4 pixels) is sent on
 * (txBaseId + g), g = 0..3. */
static uint16_t txBaseId = 0x100;

/* CAN transmit rate - independent of the sensor's fixed 16Hz read
 * rate (see mlx_app.c). Default matches "16Hz" (code 5) so behavior
 * out of the box is "send every frame". */
static uint32_t canTxIntervalMs = 62;
static uint32_t lastCanTxMs = 0;

/* Incoming command ID - fixed, not itself changeable via CAN (unlike
 * txBaseId), so a config message can never cause the device to stop
 * listening to its own logger. */
#define RX_CMD_ID 0x200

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
  uint8_t  sampleFreqCode;   /* 1=1Hz 2=2Hz 3=4Hz 4=8Hz 5=16Hz 6=32Hz - CAN tx rate only */
  uint8_t  postProcessing;   /* 0=off 1=on (tire-tracking) */
  uint8_t  emissivityRaw;    /* 1-100 -> 0.01-1.00, stored but not yet applied */
  uint8_t  canBitrateCode;   /* 1=1Mbit/s 2=500k 3=250k 4=100k */
} PendingConfig;

/* CAN transmit rate codes (1-6, see can_app.h) -> interval in ms.
 * Indexed by (code-1). Deliberately a lookup table, not a formula,
 * since 1Hz doesn't sit on the same power-of-2 pattern as the
 * sensor's own datasheet refresh-rate codes used elsewhere. */
static const uint16_t sampleFreqIntervalMs[6] = { 1000, 500, 250, 125, 62, 31 };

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
      payload[k * 2 + 0] = (uint8_t)(raw & 0xFF);        /* low byte first */
      payload[k * 2 + 1] = (uint8_t)((raw >> 8) & 0xFF);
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

/* Actually applies a confirmed config. Everything except the CAN
 * bitrate applies immediately - bitrate is deliberately DEFERRED to
 * the next power-on restart instead (stored in flash, see
 * flash_settings.h), because switching bitrate live would instantly
 * break communication with whatever's still talking at the old rate
 * - including, awkwardly, whatever just finished sending the 10
 * seconds of confirmation beats that triggered the change. */
static void applyConfig(const PendingConfig *cfg) {
  txBaseId = cfg->canBaseId & 0x7FF; /* standard CAN ID is 11 bits */

  uint8_t freqIdx = cfg->sampleFreqCode;
  if (freqIdx < 1) freqIdx = 1;
  if (freqIdx > 6) freqIdx = 6;
  canTxIntervalMs = sampleFreqIntervalMs[freqIdx - 1];

  MLX_App_SetTireTrackMode(cfg->postProcessing != 0);

  /* cfg->emissivityRaw intentionally not applied anywhere yet - see
   * the big comment above and in can_app.h. */

  /* Only touch flash if the bitrate actually differs from what's
   * already stored. A flash sector erase stalls the whole CPU for
   * roughly a second or two on this chip (code can't execute from
   * flash while it's being erased) and costs a limited erase cycle,
   * so there's no reason to pay that every time someone only changes,
   * say, the post-processing setting. */
  uint8_t storedCode;
  bool alreadyStored = FlashSettings_ReadCanBitrate(&storedCode) &&
                       (storedCode == cfg->canBitrateCode);

  if (alreadyStored) {
    MLX_Print("CAN: config CONFIRMED and applied (bitrate unchanged, "
              "no flash write needed)\r\n");
  } else if (FlashSettings_StoreCanBitrate(cfg->canBitrateCode)) {
    MLX_Print("CAN: config CONFIRMED - base ID / CAN rate / post-processing "
              "applied now; new bitrate stored, takes effect after next "
              "restart (unplug/replug)\r\n");
  } else {
    MLX_Print("CAN: config CONFIRMED and applied, but storing the new "
              "bitrate to flash FAILED - it will NOT survive a restart\r\n");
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
    if (id == RX_CMD_ID) {
      handleConfigMessage(data, len);
    }
    /* Anything else on the bus is silently ignored - hardware
     * filtering is off (see can_hw.c), so this check IS the
     * filtering. */
  }
}
