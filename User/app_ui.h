#ifndef APP_UI_H
#define APP_UI_H

#include <stdbool.h>
#include <stdint.h>

/* Owns key/TFT/beeper interaction and their process calls. The UI will display
 * state and handle local input; vehicle state transitions remain in
 * app_control and are commanded through driver_comm. */
bool app_ui_init(void);
void app_ui_process(uint32_t now_ms);

#endif
