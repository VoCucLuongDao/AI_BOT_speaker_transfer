#pragma once

#include "esp_err.h"

#include "config.h"

#if DEBUG_MODE
/* DEBUG_MODE=1: menu MP3 local doc tu SPIFFS (cm01 quet BT / cm02 play /
 * cm03 doi bai / cm04 status + chon tiep tuc/huy ket noi). Goi trong
 * app_main thay cho
 * audio_stream_init. */
esp_err_t debug_menu_init(void);
void debug_menu_boot(void);
/* Dispatcher rieng cho DEBUG_MODE (goi tu commands.c::execute_command). */
void debug_execute_command(const char *p, char *arg);
#endif
