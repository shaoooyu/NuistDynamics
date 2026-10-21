#ifndef APP_SETTINGS_H
#define APP_SETTINGS_H
#include "app_control.h"
#define APP_SETTINGS_SLOTS 6U
typedef enum {
    APP_SETTINGS_OK, APP_SETTINGS_BUSY, APP_SETTINGS_INVALID, APP_SETTINGS_IO_ERROR
} app_settings_result_t;
/* After app_control_init, before starting the control timer. Restores the
 * default slot, or leaves code defaults if no valid snapshot exists. */
void app_settings_init(void);
unsigned int app_settings_active_slot(void);
bool app_settings_load(unsigned int slot, app_control_tuning_t *tuning);
/* Always updates default slot 0; slot 1..5 additionally receives a copy.
 * Saves both atomically, then applies the default configuration.
 * No write for unchanged content. Old snapshot is retained until commit. */
app_settings_result_t app_settings_save(unsigned int slot, const app_control_tuning_t *tuning);
#endif
