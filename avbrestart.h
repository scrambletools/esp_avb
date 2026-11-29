/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * ESP_AVB Component — restarting with no flash write in flight.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* esp_restart(), once no flash erase or program is in flight and none can
 * start. For the restart after a firmware upload. */
void avb_restart(void);

#ifdef __cplusplus
}
#endif
