/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component — the restart after a firmware upload.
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
 *
 * With ESP_AVB_RESTART_CORE_RESET (ESP32-P4), the restart is a core reset
 * rather than esp_restart()'s CPU reset, which leaves the flash MSPI with
 * the app's settings for the bootloader (see the option's help). The
 * sequence is the brownout handler's: interrupts off, the other core
 * stalled, the console drained, then the ROM's system reset.
 */
#include "avbrestart.h"
#include "esp_avb.h"

#include "esp_flash.h"
#include "esp_flash_chips/esp_flash_types.h"
#include "esp_system.h"
#include "sdkconfig.h"

#if CONFIG_ESP_AVB_RESTART_CORE_RESET
#include "esp_cpu.h"
#include "esp_rom_serial_output.h"
#include "esp_rom_sys.h"
#include "riscv/rv_utils.h"
#endif

void avb_restart(void) {
#if CONFIG_SPI_FLASH_AUTO_SUSPEND
  esp_flash_t *chip = esp_flash_default_chip;
  if (chip && chip->os_func && chip->os_func->start)
    (void)chip->os_func->start(chip->os_func_data, 0);
#endif
#if CONFIG_ESP_AVB_RESTART_CORE_RESET
  rv_utils_intr_global_disable();
#if !CONFIG_ESP_SYSTEM_SINGLE_CORE_MODE
  esp_cpu_stall(esp_cpu_get_core_id() == 0 ? 1 : 0);
#endif
#if defined(CONFIG_ESP_CONSOLE_ROM_SERIAL_PORT_NUM) && \
    CONFIG_ESP_CONSOLE_ROM_SERIAL_PORT_NUM >= 0
  esp_rom_output_tx_wait_idle(CONFIG_ESP_CONSOLE_ROM_SERIAL_PORT_NUM);
#endif
  esp_rom_software_reset_system();
  for (;;) {
  }
#else
  esp_restart();
#endif
}

void esp_avb_restart(void) { avb_restart(); }
