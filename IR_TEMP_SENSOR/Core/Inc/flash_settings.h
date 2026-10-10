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

/* Reads the stored "pending CAN bitrate" code into *outCode.
 * Returns true if a valid stored value was found, false if the
 * sector is still blank (nothing ever stored) or fails a basic
 * sanity check (so corrupted/garbage flash content is never acted
 * on as if it were a real setting). */
bool FlashSettings_ReadCanBitrate(uint8_t *outCode);

/* Erases the settings sector and writes the given bitrate code, so
 * it survives a full power cycle. Call this only after your own
 * confirmation requirement (e.g. sustained 1Hz for 10s) has already
 * passed - this function itself does no debouncing/confirmation of
 * its own. Returns true on success. */
bool FlashSettings_StoreCanBitrate(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif /* FLASH_SETTINGS_H */
