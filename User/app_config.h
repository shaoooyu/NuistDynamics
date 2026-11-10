#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include "app_balance.h"
#include <stddef.h>
#define APP_CONFIG_VERSION 7U
#define APP_CONFIG_FIELD_COUNT 48U
#define APP_CONFIG_META_ROWS (APP_CONFIG_FIELD_COUNT+1U)
typedef enum { CONFIG_NONE, CONFIG_UI, CONFIG_SERIAL } app_config_source_t;
typedef struct { const char *name, *label, *unit; size_t offset; float min, max, scale, step; unsigned integer; } app_config_field_t;
extern const app_config_field_t app_config_fields[APP_CONFIG_FIELD_COUNT];
const char *app_config_validate(const app_balance_tuning_t *c);
uint32_t app_config_id(const app_balance_tuning_t *c);
uint32_t app_config_revision(void);
float app_config_value(const app_balance_tuning_t *c, unsigned field);
const app_balance_tuning_t *app_config_draft(void);
app_config_source_t app_config_owner(void);
uint32_t app_config_base_revision(void);
const char *app_config_begin(app_config_source_t source);
const char *app_config_set(app_config_source_t source, const char *field, const char *value);
/* Replace the owner's draft with the entire factory configuration, after UI/
 * serial confirmation. Applying and persisting still require explicit exit/apply. */
const char *app_config_defaults(app_config_source_t source);
const char *app_config_apply(app_config_source_t source);
const char *app_config_cancel(app_config_source_t source);
/* Backup slots 1..5 only. Load commits slot 0 and applies atomically;
 * reject any existing draft. Save copies current into a backup slot. */
const char *app_config_load(unsigned slot);
const char *app_config_save(unsigned slot);
const char *app_config_quick(const char *field, const char *value);
/* Commit current slot 0 and publish under one control update guard. */
const char *app_config_publish(const app_balance_tuning_t *c);
/* Whole rows, never silently truncated. One canonical field per metadata row. */
int app_config_format(const app_balance_tuning_t *c, uint32_t revision, unsigned row, char *out, size_t size);
/* Slow reference supported; active momentum policy remains unsupported. */
bool app_reference_manager_supported(void);
#endif
