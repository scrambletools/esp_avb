/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component — restarting with no flash write in flight.
 *
 * With flash auto-suspend, other tasks keep running during an erase or
 * program, so a restart could land in the middle of one. The flash
 * driver's start is then a mutex held through each erase or program step
 * until the chip is idle again: taking it waits out one in flight and
 * keeps a new one from starting before the restart.
 *
 * Without auto-suspend, start turns the caches off instead, and the
 * restart runs from flash, so it must not be taken (a cache error panic).
 * Nor is it needed: an erase or program step then runs with the caches
 * off and the other core stalled, so nothing restarts during one.
 */
#include "avbrestart.h"

#include "esp_flash.h"
#include "esp_flash_chips/esp_flash_types.h"
#include "esp_system.h"
#include "sdkconfig.h"

void avb_restart(void) {
#if CONFIG_SPI_FLASH_AUTO_SUSPEND
  esp_flash_t *chip = esp_flash_default_chip;
  if (chip && chip->os_func && chip->os_func->start)
    (void)chip->os_func->start(chip->os_func_data, 0);
#endif
  esp_restart();
}
