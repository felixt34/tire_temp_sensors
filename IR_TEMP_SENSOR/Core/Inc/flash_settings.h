/*
 * flash_settings.h
 * ---------------------------------------------------------------
 * Tiny non-volatile settings store, using the STM32F446RE's internal
 * flash Sector 7 (0x08060000-0x0807FFFF, 128KB - the last and
 * largest sector on this 512KB-flash part, confirmed from ST's own
 * reference manual). Firmware is nowhere near big enough to reach
 * this address, so there's no risk of colliding with program code.
 *
 * WHY THIS EXISTS: a genuine power-cycle (unplug/replug) wipes every
 * RAM-based variable in this project, AND wipes the RTC backup
 * registers too (since VBAT is tied to VDD rather than a backup
 * battery - see the power design discussion). Flash is the only
 * storage on this board that survives real power loss. Currently
 * used for exactly one thing: the pending CAN bitrate (see
 * can_app.c), which is deliberately deferred to next-boot rather
 * than applied live, since switching bitrate mid-session breaks
 * communication with whatever's still talking at the old rate.
 *
 * FLASH WEAR NOTE: this sector has a limited erase/write cycle
 * lifetime (~10,000 cycles on STM32 flash - much more generous than
 * the MLX90640's own 10-cycle EEPROM limit, but still not unlimited).
 * Writes only happen when a NEW bitrate is actually confirmed (a
 * rare, deliberate event); boot-time reads are free (reading flash
 * doesn't wear it) and happen every boot regardless.
 * ---------------------------------------------------------------
 */

#ifndef FLASH_SETTINGS_H
#define FLASH_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t canBaseId;
  uint8_t  refreshRateCode;   /* 1..7 = requested CAN output rate (1/2/4/8/16/32/64 Hz); sensor refresh is 2x this up to the MLX max */
  uint8_t  postProcessing;    /* 0=off, 1=on */
  uint8_t  emissivityRaw;     /* 1..100 -> 0.01..1.00, stored but not yet applied */
  uint8_t  canBitrateCode;    /* 1..4 = 1M/500k/250k/100k */
} FlashSettings_Config;

/* Reads the persisted runtime configuration, including the MLX refresh
 * rate, CAN base ID, post-processing mode, emissivity, and CAN bitrate.
 * Returns true only if a valid config was found. */
bool FlashSettings_ReadConfig(FlashSettings_Config *outConfig);

/* Stores the full configuration in flash so it survives a power cycle.
 * This writes to the STM32 flash sector; it does not touch the MLX
 * EEPROM at all. */
bool FlashSettings_StoreConfig(const FlashSettings_Config *config);

/* Legacy compatibility helper: reads the stored CAN bitrate code from
 * whichever config format is currently in flash. */
bool FlashSettings_ReadCanBitrate(uint8_t *outCode);

/* Legacy compatibility helper: stores the CAN bitrate while preserving
 * any other already-persisted settings in the same flash sector. */
bool FlashSettings_StoreCanBitrate(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif /* FLASH_SETTINGS_H */
