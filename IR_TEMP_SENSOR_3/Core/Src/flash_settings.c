/*
 * flash_settings.c
 * See flash_settings.h for the full explanation.
 * STM32G431KB: 128KB flash, 2KB pages, 64-bit double-word programming.
 * ---------------------------------------------------------------
 */

#include "flash_settings.h"
#include "stm32g4xx_hal.h"

/* Last 2KB page of the 128KB flash. Keep in sync with the linker
 * script, which must stop the program image before this page
 * (FLASH LENGTH = 126K). */
#define SETTINGS_PAGE_INDEX 63u
#define SETTINGS_FLASH_ADDR (FLASH_BASE + (SETTINGS_PAGE_INDEX * FLASH_PAGE_SIZE))

_Static_assert(SETTINGS_FLASH_ADDR == 0x0801F800u,
               "settings page must be the last 2KB page of the 128KB flash");

/* Blank (never-written) flash reads as 0xFFFFFFFF per word, so this
 * marker lets us distinguish "genuinely stored this value" from
 * "nothing has ever been written here". */
#define SETTINGS_MAGIC_CURRENT 0x43414E32u /* "CAN2" */

/* Record layout in 32-bit words (8 words = 4 double-words):
 *   [0] magic  [1] canBaseId  [2] refreshRateCode  [3] postProcessing
 *   [4] emissivityRaw  [5] canBitrateCode  [6] 0  [7] 0 */
#define SETTINGS_WORDS 8u

static uint64_t packDoubleWord(const uint32_t *words, uint32_t index) {
  /* Lower address = low 32 bits (little endian). */
  return (uint64_t)words[2u * index] | ((uint64_t)words[2u * index + 1u] << 32);
}

static bool writeConfigWords(const uint32_t *words) {
  /* Program double-words 1..3 first and the one holding the magic
   * (double-word 0) LAST, so an interrupted write never looks valid. */
  static const uint8_t order[] = { 1, 2, 3, 0 };

  for (uint32_t k = 0; k < sizeof(order); k++) {
    uint32_t dw = order[k];
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                          SETTINGS_FLASH_ADDR + (dw * 8u),
                          packDoubleWord(words, dw)) != HAL_OK) {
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

  uint32_t words[SETTINGS_WORDS];
  words[0] = SETTINGS_MAGIC_CURRENT;
  words[1] = (uint32_t)config->canBaseId;
  words[2] = (uint32_t)config->refreshRateCode;
  words[3] = (uint32_t)config->postProcessing;
  words[4] = (uint32_t)config->emissivityRaw;
  words[5] = (uint32_t)config->canBitrateCode;
  words[6] = 0u;
  words[7] = 0u;

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS); /* stale flags make the next op fail */

  FLASH_EraseInitTypeDef eraseInit = {0};
  eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
  eraseInit.Banks = FLASH_BANK_1;
  eraseInit.Page = SETTINGS_PAGE_INDEX;
  eraseInit.NbPages = 1;

  uint32_t pageError = 0;
  if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK) {
    HAL_FLASH_Lock();
    return false;
  }

  bool ok = writeConfigWords(words);
  HAL_FLASH_Lock();
  return ok;
}

bool FlashSettings_ReadCanBitrate(uint8_t *outCode) {
  if (outCode == NULL) return false;

  FlashSettings_Config cfg;
  if (!FlashSettings_ReadConfig(&cfg)) return false;

  *outCode = cfg.canBitrateCode;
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
  }

  cfg.canBitrateCode = code;
  return FlashSettings_StoreConfig(&cfg);
}
