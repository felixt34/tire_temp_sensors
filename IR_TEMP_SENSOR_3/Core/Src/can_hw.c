/*
 * can_hw.c
 * See can_hw.h for the mode switch (CAN_SIMULATE) and full docs.
 *
 * Custom PCB (STM32G431): uses the FDCAN1 peripheral in CLASSIC CAN
 * mode (no CAN-FD frames, no bit-rate switching) - the logger and the
 * message format are classic 11-bit CAN, same as on the Nucleo-F446
 * where this file drove bxCAN.
 *
 * Real-mode assumes CubeMX has configured, before this runs:
 *   - FDCAN1: pins PA11 (RX) / PA12 (TX), handle name "hfdcan1",
 *     Frame Format = Classic, Mode = Normal, Auto Retransmission =
 *     Disable (matches the bxCAN setup), Tx FIFO/queue mode = FIFO.
 *     (The G4's FDCAN message RAM is fixed: 3 Tx FIFO slots and 3 Rx
 *     FIFO0 slots, not configurable in CubeMX or the HAL.)
 *   - The FDCAN kernel clock selected in CubeMX (RCC -> FDCAN clock
 *     mux). The bit timing below is derived from that clock at run
 *     time, so it stays exact if the clock tree is changed.
 *   - A logging console is optional (see mlx_platform_stm32_hal.c);
 *     with none configured, the messages below are simply discarded.
 * ---------------------------------------------------------------
 */

#include "can_hw.h"
#include "mlx_platform.h"
#include "flash_settings.h"
#include "stm32g4xx_hal.h"
#include <stdio.h>
#include <string.h>

/* Shared by both the simulate and real-hardware Init paths below:
 * checks flash for a bitrate that was confirmed via CAN but
 * deliberately deferred to "apply at next restart" (see can_app.c) -
 * applies it now if one's present. CAN_HW_SetBitrate() itself is
 * mode-aware (prints in simulate mode, really reconfigures the
 * peripheral in real mode), so this one call does the right thing
 * either way. */
static void applyStoredBitrateIfAny(void) {
  uint8_t storedCode;
  if (FlashSettings_ReadCanBitrate(&storedCode)) {
    MLX_Print("CAN: applying bitrate stored from a previous confirmed change\r\n");
    CAN_HW_SetBitrate(storedCode);
  }
}

#if CAN_SIMULATE

static uint32_t lastSendMs = 0;
static bool haveLastSend = false;

int CAN_HW_Init(void) {
  MLX_Print("CAN: SIMULATE mode active - no transceiver required.\r\n");
  MLX_Print("CAN: printing frames instead of transmitting them.\r\n");
  applyStoredBitrateIfAny();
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

#else /* real hardware: FDCAN1 + TJA1051T-3 */

extern FDCAN_HandleTypeDef hfdcan1;
#define MCAN (&hfdcan1)

/* FDCAN reports the frame length as a DLC code shifted into the
 * DataLength field (FDCAN_DLC_BYTES_n == n << 16). For 0..8 bytes the
 * code equals the byte count, so classic CAN converts with a shift. */
static uint32_t dlcCodeFromLen(uint8_t len) {
  /* STM32G4 HAL: DataLength is the plain DLC code (FDCAN_DLC_BYTES_8 =
   * 8), NOT pre-shifted by 16 like the H7 HAL. For classic CAN, 0..8
   * map to themselves. */
  return (len > 8u) ? 8u : (uint32_t)len;
}

static uint8_t lenFromDlcCode(uint32_t dataLength) {
  uint32_t dlc = dataLength & 0xFu;
  return (uint8_t)(dlc > 8u ? 8u : dlc); /* classic CAN: 9..15 mean 8 */
}

static int configureDefaultFilter(void) {
  /* Accept every standard frame into RX FIFO0, "software does the
   * real filtering" (can_app.c checks the ID) - same approach as the
   * old accept-all bxCAN filter. Extended IDs are accepted too (they
   * land in FIFO0 and are ignored by can_app.c); remote frames are
   * rejected. */
  return HAL_FDCAN_ConfigGlobalFilter(MCAN,
                                      FDCAN_ACCEPT_IN_RX_FIFO0,
                                      FDCAN_ACCEPT_IN_RX_FIFO0,
                                      FDCAN_REJECT_REMOTE,
                                      FDCAN_REJECT_REMOTE) == HAL_OK
             ? 0 : -1;
}

int CAN_HW_Init(void) {
  if (configureDefaultFilter() != 0) return -1;
  if (HAL_FDCAN_Start(MCAN) != HAL_OK) return -2;

  MLX_Print("CAN: FDCAN1 started in classic mode (real hardware mode)\r\n");

  applyStoredBitrateIfAny(); /* picks up a bitrate confirmed-but-deferred
                              * from a previous session, if any */
  return 0;
}

/* FDCAN's protocol status (PSR) and error counters (ECR) report
 * whether the peripheral is actually attempting to transmit and
 * failing (bus-off, error-passive - almost always caused by no other
 * node ACKing frames, e.g. a sniffer in pure listen-only mode, or a
 * bit-rate mismatch) versus some other problem. Only prints when
 * something is actually wrong, so normal operation stays quiet.
 * LastErrorCode per the reference manual:
 *   0=no error 1=stuff 2=form 3=acknowledgment 4=bit recessive
 *   5=bit dominant 6=CRC 7=no change since last read */
static void printCanDiagnosticsIfBad(void) {
  FDCAN_ProtocolStatusTypeDef ps;
  FDCAN_ErrorCountersTypeDef ec;
  if (HAL_FDCAN_GetProtocolStatus(MCAN, &ps) != HAL_OK) return;
  if (HAL_FDCAN_GetErrorCounters(MCAN, &ec) != HAL_OK) return;

  bool boff = ps.BusOff != 0;
  bool epvf = ps.ErrorPassive != 0;
  bool ewgf = ps.Warning != 0;
  uint8_t lec = (uint8_t)ps.LastErrorCode;

  /* LEC 0 = none, 7 = "no change"; both mean nothing new to report. */
  if (!ewgf && !epvf && !boff && (lec == 0 || lec == 7)) return;

  char buf[96];
  snprintf(buf, sizeof(buf),
           "CAN DIAG: BOFF=%d EPVF=%d EWGF=%d LEC=%u TEC=%u REC=%u\r\n",
           boff, epvf, ewgf, lec, (unsigned)ec.TxErrorCnt, (unsigned)ec.RxErrorCnt);
  MLX_Print(buf);

  if (boff) {
    MLX_Print("CAN DIAG: BUS-OFF - the chip gave up transmitting after too many "
              "failed attempts. Very likely cause: nothing on the bus is "
              "ACKing frames (or the bit rate does not match the logger).\r\n");
  } else if (lec == 3) {
    MLX_Print("CAN DIAG: LEC=3 (Acknowledgment Error) - frames are being sent "
              "but nothing is ACKing them. Same likely cause as above.\r\n");
  }
}

/* A bus-off FDCAN stays off the bus until software restarts it (the
 * old bxCAN setup also had auto bus-off recovery disabled, so a sensor
 * that went bus-off stayed silent until power-cycled). Restart at most
 * every 500ms: Stop puts the peripheral in INIT, Start leaves it, after
 * which the controller waits out the standard 128 x 11 recessive-bit
 * recovery before transmitting again. */
static void recoverIfBusOff(void) {
  static uint32_t lastRecoverMs = 0;
  FDCAN_ProtocolStatusTypeDef ps;
  if (HAL_FDCAN_GetProtocolStatus(MCAN, &ps) != HAL_OK) return;
  if (!ps.BusOff) return;

  uint32_t nowMs = HAL_GetTick();
  if ((nowMs - lastRecoverMs) < 500u && lastRecoverMs != 0) return;
  lastRecoverMs = nowMs;

  MLX_Print("CAN: bus-off detected, restarting FDCAN\r\n");
  HAL_FDCAN_Stop(MCAN);
  HAL_FDCAN_Start(MCAN);
}

bool CAN_HW_Send(uint16_t stdId, const uint8_t *data, uint8_t len) {
  if (len > 8) len = 8;

  recoverIfBusOff();

  FDCAN_TxHeaderTypeDef txHeader = {0};
  txHeader.Identifier = stdId;
  txHeader.IdType = FDCAN_STANDARD_ID;
  txHeader.TxFrameType = FDCAN_DATA_FRAME;
  txHeader.DataLength = dlcCodeFromLen(len);
  txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  txHeader.BitRateSwitch = FDCAN_BRS_OFF;
  txHeader.FDFormat = FDCAN_CLASSIC_CAN;
  txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  txHeader.MessageMarker = 0;

  uint8_t payload[8] = {0};
  memcpy(payload, data, len);

  /* The TX FIFO has 3 slots (fixed on the G4) but each cycle sends 4
   * pixel frames back to back, so the 4th must wait for the first to
   * leave the wire. Wait briefly for a free slot rather than dropping
   * a frame silently, with a timeout so a dead or unacknowledged bus
   * can't stall the main loop. A frame takes ~0.25ms on the wire at
   * 500kbit/s (~1.3ms at 100kbit/s). */
  uint32_t waitStartMs = HAL_GetTick();
  while (HAL_FDCAN_GetTxFifoFreeLevel(MCAN) == 0) {
    if ((HAL_GetTick() - waitStartMs) > 10u) {
      printCanDiagnosticsIfBad();
      return false; /* no slot freed within 10ms - drop this frame */
    }
  }

  bool ok = HAL_FDCAN_AddMessageToTxFifoQ(MCAN, &txHeader, payload) == HAL_OK;

  printCanDiagnosticsIfBad();

  return ok;
}

bool CAN_HW_Poll(uint16_t *stdId, uint8_t *data, uint8_t *len) {
  if (HAL_FDCAN_GetRxFifoFillLevel(MCAN, FDCAN_RX_FIFO0) == 0) return false;

  FDCAN_RxHeaderTypeDef rxHeader;
  uint8_t rxData[8];
  if (HAL_FDCAN_GetRxMessage(MCAN, FDCAN_RX_FIFO0, &rxHeader, rxData) != HAL_OK) return false;

  /* Extended-ID frames are not part of this protocol: consume and drop
   * them (they would otherwise alias a standard ID's low 11 bits). */
  if (rxHeader.IdType != FDCAN_STANDARD_ID) return false;

  uint8_t n = lenFromDlcCode(rxHeader.DataLength);
  memcpy(data, rxData, n);

  *stdId = (uint16_t)rxHeader.Identifier;
  *len = n;
  return true;
}

/* Picks an exact bit-timing for the requested bit rate from the FDCAN
 * kernel clock: bitrate = clk / (prescaler * tq), tq = time quanta per
 * bit. Tries a few tq counts and takes the first that divides exactly
 * (e.g. 80MHz -> 16 tq; 170MHz -> 17 tq). Sample point ~85% (seg2 =
 * 15% of the bit, min 2 tq). The sync jump width equals seg2, the
 * largest the controller allows, which gives the most room to absorb
 * clock drift on an internal (no-crystal) oscillator. */
static bool computeBitTiming(uint32_t clkHz, uint32_t bitrate,
                             uint32_t *prescaler, uint32_t *seg1, uint32_t *seg2) {
  static const uint8_t tqCandidates[] = { 16, 17, 18, 20, 15, 14, 12, 10, 8 };

  for (uint32_t i = 0; i < sizeof(tqCandidates); i++) {
    uint32_t tq = tqCandidates[i];
    uint32_t denom = bitrate * tq;
    if (clkHz % denom != 0) continue;

    uint32_t presc = clkHz / denom;
    if (presc < 1u || presc > 512u) continue;

    uint32_t s2 = (tq * 15u + 50u) / 100u;
    if (s2 < 2u) s2 = 2u;
    *prescaler = presc;
    *seg2 = s2;
    *seg1 = tq - 1u - s2;
    return true;
  }
  return false;
}

bool CAN_HW_SetBitrate(uint8_t code) {
  uint32_t bitrate;
  switch (code) {
    case 1: bitrate = 1000000u; break;
    case 2: bitrate =  500000u; break;
    case 3: bitrate =  250000u; break;
    case 4: bitrate =  100000u; break;
    default:
      MLX_Print("CAN: invalid bitrate code, ignoring\r\n");
      return false;
  }

  uint32_t clkHz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
  uint32_t prescaler, seg1, seg2;
  if (clkHz == 0u || !computeBitTiming(clkHz, bitrate, &prescaler, &seg1, &seg2)) {
    MLX_Print("CAN: no exact bit timing for this FDCAN clock, ignoring\r\n");
    return false;
  }

  HAL_FDCAN_Stop(MCAN);

  MCAN->Init.NominalPrescaler = prescaler;
  MCAN->Init.NominalSyncJumpWidth = seg2;
  MCAN->Init.NominalTimeSeg1 = seg1;
  MCAN->Init.NominalTimeSeg2 = seg2;

  if (HAL_FDCAN_Init(MCAN) != HAL_OK) {
    MLX_Print("CAN: bitrate re-init failed\r\n");
    return false;
  }

  if (configureDefaultFilter() != 0) {
    MLX_Print("CAN: re-applying CAN filter after bitrate change failed\r\n");
    return false;
  }

  if (HAL_FDCAN_Start(MCAN) != HAL_OK) {
    MLX_Print("CAN: FDCAN1 restart after bitrate change failed\r\n");
    return false;
  }

  MLX_Print("CAN: bitrate changed\r\n");
  return true;
}

#endif /* CAN_SIMULATE */
