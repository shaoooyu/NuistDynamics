#ifndef APP_UI_H
#define APP_UI_H

#include <stdbool.h>
#include <stdint.h>

/* Main-loop owner of keys and asynchronous TFT drawing.  The home page is a
 * six-value instrument layout for attitude, motor feedback and host targets;
 * the remaining pages expose tuning, profiles and link/fault diagnostics.
 * Tuning edits values in their list rows; exiting TUNE persists the draft
 * to the default profile. UI never
 * directly writes actuator commands. Call process frequently. */
bool app_ui_init(void);
void app_ui_process(uint32_t now_ms);

#endif
