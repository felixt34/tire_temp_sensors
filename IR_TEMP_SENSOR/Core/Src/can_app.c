/*
 * can_app.c
 * See can_app.h for the wire-format, timing, and debug-console
 * documentation.
 * ---------------------------------------------------------------
 */

#include "can_app.h"
#include "can_hw.h"
#include "mlx_app.h"
#include "mlx_platform.h"
#include "mlx_strip_calc.h" /* for STRIP_NUM_PIXELS */
#include "stm32f4xx_hal.h"  /* for HAL_GetTick(), HAL_UART_Receive/__HAL_UART_GET_FLAG */
#include <string.h>

extern UART_HandleTypeDef huart2;

/* Outgoing pixel-data base ID - runtime-changeable via CMD_SET_TX_ID.
 * Group g (of 4 pixels) is sent on (txBaseId + g), g = 0..3. */
static uint16_t txBaseId = 0x100;

/* CAN transmit rate - independent of the sensor's fixed 16Hz read
 * rate (see mlx_app.c and the big comment in can_app.h). Default
 * matches 16Hz (~62ms) so behavior out of the box is "send every
 * frame", same as before this was made configurable. */
static uint32_t canTxIntervalMs = 62;
static uint32_t lastCanTxMs = 0;

/* Incoming command ID - deliberately fixed, not changeable, so a
 * mistaken CMD_SET_TX_ID can never cause the device to stop listening
 * to its own logger. */
#define RX_CMD_ID 0x200

/* Command opcodes (payload byte 0) */
#define CMD_SET_CAN_TX_RATE  0x01 /* byte1 = rate code, 0-5 (0.5Hz..16Hz) -
                                    * CAN output rate only, see can_app.h */
#define CMD_SET_TX_ID         0x02 /* bytes1-2 = new 11-bit base ID, big-endian */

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

static void handleCommand(const uint8_t *data, uint8_t len) {
  if (len < 1) return;

  switch (data[0]) {
    case CMD_SET_CAN_TX_RATE:
      if (len >= 2) {
        uint8_t code = data[1];
        if (code > 5) code = 5; /* don't allow requesting faster than the
                                  * sensor's own fixed 16Hz data rate -
                                  * there's no new data to send faster
                                  * than that anyway */
        canTxIntervalMs = 2000u / (1u << code);
      }
      break;

    case CMD_SET_TX_ID:
      if (len >= 3) {
        uint16_t newId = ((uint16_t)data[1] << 8) | data[2];
        txBaseId = newId & 0x7FF; /* standard CAN ID is 11 bits */
      }
      break;

    default:
      break; /* unknown opcode - ignore rather than fail */
  }
}

/* --- UART debug console: type commands to exercise handleCommand()
 * without needing a real CAN frame at all --- */
#if CAN_DEBUG_UART_COMMANDS

#define DEBUG_LINE_BUF_LEN 16
static char debugLineBuf[DEBUG_LINE_BUF_LEN];
static uint8_t debugLineLen = 0;

static uint8_t hexNibble(char c) {
  if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
  return 0;
}

static void parseDebugLine(const char *line) {
  size_t len = strlen(line);

  if (len >= 2 && line[0] == 'r' && line[1] >= '0' && line[1] <= '5') {
    uint8_t data[2] = { CMD_SET_CAN_TX_RATE, (uint8_t)(line[1] - '0') };
    MLX_Print("DEBUG: injecting SET_CAN_TX_RATE\r\n");
    handleCommand(data, 2);

  } else if (len >= 4 && line[0] == 't') {
    uint16_t val = (uint16_t)(((uint16_t)hexNibble(line[1]) << 8) |
                               ((uint16_t)hexNibble(line[2]) << 4) |
                               (uint16_t)hexNibble(line[3]));
    uint8_t data[3] = { CMD_SET_TX_ID, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    MLX_Print("DEBUG: injecting SET_TX_ID\r\n");
    handleCommand(data, 3);

  } else {
    MLX_Print("DEBUG: unrecognized - use 'r<0-5>' or 't<3 hex digits>'\r\n");
  }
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
      handleCommand(data, len);
    }
    /* Anything else on the bus is silently ignored - hardware
     * filtering is off (see can_hw.c), so this check IS the
     * filtering. */
  }
}
