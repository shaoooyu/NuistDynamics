#ifndef APP_STORAGE_H
#define APP_STORAGE_H
#include "app_balance.h"
#define APP_STORAGE_SLOTS 6U
typedef enum {
    APP_STORAGE_OK, APP_STORAGE_BUSY, APP_STORAGE_INVALID, APP_STORAGE_IO_ERROR
} app_storage_result_t;
/* After app_control_init, before starting the control timer. Restores the
 * default slot, or leaves code defaults if no valid snapshot exists. */
void app_storage_init(void);
/* Main-loop APIs. Get copies the applied RAM configuration atomically.
 * Apply validates and configures the algorithm only while control is stopped;
 * it does not write Flash. Save below persists first, then applies. */
void app_storage_get_tuning(app_balance_tuning_t *tuning);
bool app_storage_tuning_valid(const app_balance_tuning_t *tuning);
bool app_storage_apply_tuning(const app_balance_tuning_t *tuning);
unsigned int app_storage_active_slot(void);
/* Copy a saved slot from the RAM cache populated by init/save. Does not read
 * Flash again, apply the configuration, or change the default slot. */
bool app_storage_read_slot(unsigned int slot, app_balance_tuning_t *tuning);
/* Always updates default slot 0; slot 1..5 additionally receives a copy.
 * Saves both atomically, then applies the default configuration.
 * No write for unchanged content. Old snapshot is retained until commit. */
app_storage_result_t app_storage_save(unsigned int slot, const app_balance_tuning_t *tuning);
#endif
