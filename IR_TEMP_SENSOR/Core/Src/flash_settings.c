/*
 * flash_settings.c
 * See flash_settings.h for the full explanation.
 * ---------------------------------------------------------------
 */

#include "flash_settings.h"
#include "stm32f4xx_hal.h"

/* Start of Sector 7 - see the header comment for why this address is
 * safe to dedicate to settings storage. */
#define SETTINGS_FLASH_ADDR 0x08060000u

/* Blank (never-written) flash reads as 0xFFFFFFFF per word, so this
 * marker lets us distinguish "genuinely stored this value" from
 * "nothing has ever been written here" - without it, a freshly
 * erased/blank chip could look like it has a (garbage) stored
 * setting. */
#define SETTINGS_MAGIC 0x43414E31u /* arbitrary, spells "CAN1" in ASCII */

bool FlashSettings_ReadCanBitrate(uint8_t *outCode) {
  uint32_t magic = *(volatile uint32_t *)(SETTINGS_FLASH_ADDR);
  uint32_t value = *(volatile uint32_t *)(SETTINGS_FLASH_ADDR + 4);

  if (magic != SETTINGS_MAGIC) return false; /* never written (or corrupted) */
  if (value < 1 || value > 4) return false;  /* outside the valid bitrate
                                                * code range - don't act on
                                                * garbage */

  *outCode = (uint8_t)value;
  return true;
}

bool FlashSettings_StoreCanBitrate(uint8_t code) {
  HAL_FLASH_Unlock();

  FLASH_EraseInitTypeDef eraseInit = {0};
  eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
  eraseInit.Sector = FLASH_SECTOR_7;
  eraseInit.NbSectors = 1;
  eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3; /* 2.7-3.6V, matches this board's 3.3V supply */

  uint32_t sectorError = 0;
  if (HAL_FLASHEx_Erase(&eraseInit, &sectorError) != HAL_OK) {
    HAL_FLASH_Lock();
    return false;
  }

  bool ok = true;
  if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, SETTINGS_FLASH_ADDR, SETTINGS_MAGIC) != HAL_OK) {
    ok = false;
  }
  if (ok && HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, SETTINGS_FLASH_ADDR + 4, (uint32_t)code) != HAL_OK) {
    ok = false;
  }

  HAL_FLASH_Lock();
  return ok;
}
