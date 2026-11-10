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
bool app_storage_has_saved(void);
/* Main-loop APIs. Get copies the applied RAM configuration atomically.
 * Apply persists slot 0 then configures the algorithm under one STOP guard.
 * Save below only accepts applied configuration. */
void app_storage_get_tuning(app_balance_tuning_t *tuning);
bool app_storage_tuning_valid(const app_balance_tuning_t *tuning);
bool app_storage_apply_tuning(const app_balance_tuning_t *tuning);
/* Main-loop transaction: validate, commit/verify slot 0, then publish RAM.
 * Failure leaves RAM unchanged; unchanged Flash contents are not erased. */
app_storage_result_t app_storage_commit_current(const app_balance_tuning_t *tuning);
unsigned int app_storage_active_slot(void);
/* Copy a saved slot from the RAM cache populated by init/save. Does not read
 * Flash again, apply the configuration, or change the default slot. */
bool app_storage_read_slot(unsigned int slot, app_balance_tuning_t *tuning);
/* Always updates default slot 0; slot 1..5 additionally receives a copy.
 * Saves both atomically; never applies a draft.
 * No write for unchanged content. Old snapshot is retained until commit. */
app_storage_result_t app_storage_save(unsigned int slot, const app_balance_tuning_t *tuning);
#endif
