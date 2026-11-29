/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component — restarting with no flash write in flight.
 *
 * A restart while another task's flash erase or program was in flight left
 * the chip busy as the bootloader read the app image: with auto-suspend on,
 * the bootloader failed to load the selected slot and fell back to the
 * other one (a bridge, 2026-11-29: one restart in 13 after a coprocessor
 * upload).
 * The flash driver holds its lock through each erase or program step until
 * the chip is idle again, so taking it waits out one in flight and keeps a
 * new one from starting before the restart.
 */
#include "avbrestart.h"

#include "esp_flash.h"
#include "esp_flash_chips/esp_flash_types.h"
#include "esp_system.h"

void avb_restart(void) {
  esp_flash_t *chip = esp_flash_default_chip;
  if (chip && chip->os_func && chip->os_func->start)
    (void)chip->os_func->start(chip->os_func_data, 0);
  esp_restart();
}
