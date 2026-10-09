/*
 * can_hw.c
 * See can_hw.h for the mode switch (CAN_SIMULATE) and full docs.
 *
 * Real-mode assumes CubeMX has configured, before this runs:
 *   - CAN1: pins PA11 (CAN1_RX) / PA12 (CAN1_TX), Master mode, bit
 *     timing set for your chosen rate (500kbps to match what was
 *     already set up - CubeMX shows the resulting achieved bitrate
 *     live as you adjust Prescaler/Time Segments, given your actual
 *     clock configuration, so let it compute the exact register
 *     values rather than hand-deriving them).
 *     Handle name expected: "hcan1".
 *   - USART2 (already set up from the sensor side) for MLX_Print(),
 *     which this file reuses for both simulate-mode output and real
 *     mode's init notice.
 * ---------------------------------------------------------------
 */

#include "can_hw.h"
#include "mlx_platform.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>

#if CAN_SIMULATE

static uint32_t lastSendMs = 0;
static bool haveLastSend = false;

int CAN_HW_Init(void) {
  MLX_Print("CAN: SIMULATE mode active - no transceiver required.\r\n");
  MLX_Print("CAN: printing frames instead of transmitting them.\r\n");
  return 0;
}

bool CAN_HW_Send(uint16_t stdId, const uint8_t *data, uint8_t len) {
  if (len > 8) len = 8;

  uint32_t nowMs = HAL_GetTick();
  int32_t deltaMs = haveLastSend ? (int32_t)(nowMs - lastSendMs) : -1;
  lastSendMs = nowMs;
  haveLastSend = true;

  /* Only integer/hex format specifiers used below (%lu, %ld, %02X,
   * %03X) - unlike MLX_PrintFloat elsewhere in this project, plain
   * integer formatting works fine on newlib-nano without needing the
   * special "-u _printf_float" linker flag, so snprintf is safe here. */
  char buf[96];
  int n = snprintf(buf, sizeof(buf), "[t=%lums", (unsigned long)nowMs);

  if (deltaMs >= 0) {
    n += snprintf(buf + n, (size_t)(sizeof(buf) - n), " dt=%ldms", (long)deltaMs);
  } else {
    n += snprintf(buf + n, (size_t)(sizeof(buf) - n), " dt=--"); /* first send */
  }

  n += snprintf(buf + n, (size_t)(sizeof(buf) - n), "] CAN TX id=0x%03X data=", stdId);

  for (uint8_t i = 0; i < len; i++) {
    n += snprintf(buf + n, (size_t)(sizeof(buf) - n), "%02X ", data[i]);
  }
  snprintf(buf + n, (size_t)(sizeof(buf) - n), "\r\n");

  MLX_Print(buf);
  return true;
}

bool CAN_HW_Poll(uint16_t *stdId, uint8_t *data, uint8_t *len) {
  (void)stdId;
  (void)data;
  (void)len;
  return false; /* no real bus to receive from in simulate mode */
}

bool CAN_HW_SetBitrate(uint8_t code) {
  const char *label;
  switch (code) {
    case 1: label = "1 Mbit/s";   break;
    case 2: label = "500 kbit/s"; break;
    case 3: label = "250 kbit/s"; break;
    case 4: label = "100 kbit/s"; break;
    default:
      MLX_Print("CAN: invalid bitrate code, ignoring\r\n");
      return false;
  }
  MLX_Print("CAN: SIMULATE mode - would switch bitrate to ");
  MLX_Print(label);
  MLX_Print("\r\n");
  return true;
}

#else /* real hardware: CAN1 + TJA1051T-3 */

extern CAN_HandleTypeDef hcan1;
#define MCAN (&hcan1)

int CAN_HW_Init(void) {
  CAN_FilterTypeDef filt = {0};
  filt.FilterBank = 0;
  filt.FilterMode = CAN_FILTERMODE_IDMASK;
  filt.FilterScale = CAN_FILTERSCALE_32BIT;
  filt.FilterIdHigh = 0x0000;
  filt.FilterIdLow = 0x0000;
  filt.FilterMaskIdHigh = 0x0000;
  filt.FilterMaskIdLow = 0x0000; /* mask=0 -> accept everything; same
                                   * "software does the real filtering"
                                   * approach used in can_app.c */
  filt.FilterFIFOAssignment = CAN_RX_FIFO0;
  filt.FilterActivation = ENABLE;
  filt.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(MCAN, &filt) != HAL_OK) return -1;
  if (HAL_CAN_Start(MCAN) != HAL_OK) return -2;

  MLX_Print("CAN: CAN1 started (real hardware mode)\r\n");
  return 0;
}

/* bxCAN's Error Status Register (ESR) directly reports whether the
 * peripheral is actually attempting to transmit and failing (bus-off,
 * error-passive - almost always caused by no other node ACKing
 * frames, e.g. a sniffer in pure listen-only mode) versus some other
 * problem. Only prints when something is actually wrong, so normal
 * operation stays quiet. LEC (Last Error Code) decode per the bxCAN
 * reference manual:
 *   0=no error 1=stuff 2=form 3=acknowledgment 4=bit recessive
 *   5=bit dominant 6=CRC 7=set by software */
static void printCanDiagnosticsIfBad(void) {
  uint32_t esr = MCAN->Instance->ESR;
  bool ewgf = (esr & (1u << 0)) != 0;
  bool epvf = (esr & (1u << 1)) != 0;
  bool boff = (esr & (1u << 2)) != 0;
  uint8_t lec = (uint8_t)((esr >> 4) & 0x7);
  uint8_t tec = (uint8_t)((esr >> 16) & 0xFF);
  uint8_t rec = (uint8_t)((esr >> 24) & 0xFF);

  if (!ewgf && !epvf && !boff && lec == 0) return; /* all clear, nothing to report */

  char buf[96];
  snprintf(buf, sizeof(buf),
           "CAN DIAG: BOFF=%d EPVF=%d EWGF=%d LEC=%u TEC=%u REC=%u\r\n",
           boff, epvf, ewgf, lec, tec, rec);
  MLX_Print(buf);

  if (boff) {
    MLX_Print("CAN DIAG: BUS-OFF - the chip gave up transmitting after too many "
              "failed attempts. Very likely cause: nothing on the bus is "
              "ACKing frames (e.g. your sniffer is in a pure listen-only/"
              "monitor mode rather than an active mode).\r\n");
  } else if (lec == 3) {
    MLX_Print("CAN DIAG: LEC=3 (Acknowledgment Error) - frames are being sent "
              "but nothing is ACKing them. Same likely cause as above.\r\n");
  }
}

bool CAN_HW_Send(uint16_t stdId, const uint8_t *data, uint8_t len) {
  if (len > 8) len = 8;

  CAN_TxHeaderTypeDef txHeader = {0};
  txHeader.StdId = stdId;
  txHeader.IDE = CAN_ID_STD;
  txHeader.RTR = CAN_RTR_DATA;
  txHeader.DLC = len;

  uint8_t payload[8] = {0};
  memcpy(payload, data, len);

  uint32_t mailbox;
  bool ok = HAL_CAN_AddTxMessage(MCAN, &txHeader, payload, &mailbox) == HAL_OK;

  printCanDiagnosticsIfBad();

  return ok;
}

bool CAN_HW_Poll(uint16_t *stdId, uint8_t *data, uint8_t *len) {
  if (HAL_CAN_GetRxFifoFillLevel(MCAN, CAN_RX_FIFO0) == 0) return false;

  CAN_RxHeaderTypeDef rxHeader;
  if (HAL_CAN_GetRxMessage(MCAN, CAN_RX_FIFO0, &rxHeader, data) != HAL_OK) return false;

  *stdId = (uint16_t)rxHeader.StdId;
  *len = (uint8_t)rxHeader.DLC;
  return true;
}

bool CAN_HW_SetBitrate(uint8_t code) {
  /* TODO: Prescaler/TimeSeg1/TimeSeg2 below are PLACEHOLDERS - bxCAN
   * bit timing depends on your board's actual APB1 clock frequency,
   * which hasn't been provided yet. Check CubeMX's Clock Configuration
   * tab for the APB1 timer clock value and these need to be computed
   * from that before this will produce a correct bitrate on the bus.
   * Getting this wrong won't cause an obvious compile/runtime error -
   * it'll just produce a CAN bus running at the wrong speed, which
   * looks like "nothing works" without an oscilloscope/logic analyzer
   * to catch it - do not trust these numbers as-is. */
  uint32_t prescaler;
  switch (code) {
    case 1: prescaler = 0;  break; /* PLACEHOLDER - 1 Mbit/s */
    case 2: prescaler = 0;  break; /* PLACEHOLDER - 500 kbit/s */
    case 3: prescaler = 0;  break; /* PLACEHOLDER - 250 kbit/s */
    case 4: prescaler = 0;  break; /* PLACEHOLDER - 100 kbit/s */
    default:
      MLX_Print("CAN: invalid bitrate code, ignoring\r\n");
      return false;
  }

  HAL_CAN_Stop(MCAN);

  MCAN->Init.Prescaler = prescaler;
  /* MCAN->Init.TimeSeg1 = ...; MCAN->Init.TimeSeg2 = ...; also TODO */

  if (HAL_CAN_Init(MCAN) != HAL_OK) {
    MLX_Print("CAN: bitrate re-init failed\r\n");
    return false;
  }

  if (HAL_CAN_Start(MCAN) != HAL_OK) {
    MLX_Print("CAN: CAN1 restart after bitrate change failed\r\n");
    return false;
  }

  MLX_Print("CAN: bitrate changed (see TODO in can_hw.c - verify with scope)\r\n");
  return true;
}

#endif /* CAN_SIMULATE */
