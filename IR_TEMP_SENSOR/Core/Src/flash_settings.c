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
 * "nothing has ever been written here". We keep the legacy CAN1 tag
 * for backwards-compatibility with the old single-field format. */
#define SETTINGS_MAGIC_LEGACY 0x43414E31u /* "CAN1" */
#define SETTINGS_MAGIC_CURRENT 0x43414E32u /* "CAN2" */

static bool writeConfigWords(const uint32_t *words, uint32_t count) {
  for (uint32_t i = 0; i < count; i++) {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                          SETTINGS_FLASH_ADDR + (i * 4),
                          words[i]) != HAL_OK) {
      HAL_FLASH_Lock();
      return false;
    }
  }
  return true;
}

bool FlashSettings_ReadConfig(FlashSettings_Config *outConfig) {
  if (outConfig == NULL) return false;

  uint32_t magic = *(volatile uint32_t *)(SETTINGS_FLASH_ADDR);
  if (magic != SETTINGS_MAGIC_CURRENT) return false;

  uint32_t *words = (uint32_t *)(SETTINGS_FLASH_ADDR + 4);
  outConfig->canBaseId = (uint16_t)words[0];
  outConfig->refreshRateCode = (uint8_t)words[1];
  outConfig->postProcessing = (uint8_t)words[2];
  outConfig->emissivityRaw = (uint8_t)words[3];
  outConfig->canBitrateCode = (uint8_t)words[4];

  if (outConfig->canBaseId == 0xFFFFu || outConfig->canBaseId > 0x7FFu) {
    return false;
  }
  if (outConfig->refreshRateCode < 1 || outConfig->refreshRateCode > 7) {
    return false;
  }
  if (outConfig->postProcessing > 1) {
    return false;
  }
  if (outConfig->emissivityRaw < 1 || outConfig->emissivityRaw > 100) {
    return false;
  }
  if (outConfig->canBitrateCode < 1 || outConfig->canBitrateCode > 4) {
    return false;
  }

  return true;
}

bool FlashSettings_StoreConfig(const FlashSettings_Config *config) {
  if (config == NULL) return false;

  if (config->canBaseId > 0x7FFu) return false;
  if (config->refreshRateCode < 1 || config->refreshRateCode > 7) return false;
  if (config->postProcessing > 1) return false;
  if (config->emissivityRaw < 1 || config->emissivityRaw > 100) return false;
  if (config->canBitrateCode < 1 || config->canBitrateCode > 4) return false;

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

  uint32_t words[7];
  words[0] = SETTINGS_MAGIC_CURRENT;
  words[1] = (uint32_t)config->canBaseId;
  words[2] = (uint32_t)config->refreshRateCode;
  words[3] = (uint32_t)config->postProcessing;
  words[4] = (uint32_t)config->emissivityRaw;
  words[5] = (uint32_t)config->canBitrateCode;
  words[6] = 0u;

  bool ok = writeConfigWords(words, 7);
  HAL_FLASH_Lock();
  return ok;
}

bool FlashSettings_ReadCanBitrate(uint8_t *outCode) {
  if (outCode == NULL) return false;

  FlashSettings_Config cfg;
  if (FlashSettings_ReadConfig(&cfg)) {
    *outCode = cfg.canBitrateCode;
    return true;
  }

  uint32_t magic = *(volatile uint32_t *)(SETTINGS_FLASH_ADDR);
  uint32_t value = *(volatile uint32_t *)(SETTINGS_FLASH_ADDR + 4);

  if (magic != SETTINGS_MAGIC_LEGACY) return false;
  if (value < 1 || value > 4) return false;

  *outCode = (uint8_t)value;
  return true;
}

bool FlashSettings_StoreCanBitrate(uint8_t code) {
  FlashSettings_Config cfg;
  bool hadConfig = FlashSettings_ReadConfig(&cfg);
  if (!hadConfig) {
    cfg.canBaseId = 0x100u;
    cfg.refreshRateCode = 5u; /* 16 Hz default */
    cfg.postProcessing = 1u;
    cfg.emissivityRaw = 100u;
    cfg.canBitrateCode = code;
    return FlashSettings_StoreConfig(&cfg);
  }

  cfg.canBitrateCode = code;
  return FlashSettings_StoreConfig(&cfg);
}
