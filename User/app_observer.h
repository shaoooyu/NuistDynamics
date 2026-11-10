#ifndef APP_OBSERVER_H
#define APP_OBSERVER_H

#include "app_balance.h"
#include <stdbool.h>
#include <stdint.h>

enum {
    APP_OBSERVER_VALID = 1U,
    APP_OBSERVER_ON = 2U,
    APP_OBSERVER_FRESH = 4U,
    APP_OBSERVER_STALE_ANGLE = 8U,
    APP_OBSERVER_MOTION = 16U,
    APP_OBSERVER_BIAS_UPDATE = 32U,
    APP_OBSERVER_INNOVATION_CLIPPED = 64U,
    APP_OBSERVER_CORRECTION_SLEW = 128U,
    APP_OBSERVER_LIMIT = 256U, /* v2: disagreement rejection, not projection */
    APP_OBSERVER_RESET = 512U,
    APP_OBSERVER_ANGLE_UPDATED = 1024U,
    APP_OBSERVER_UNCERTAIN = 2048U, /* latched diagnostic; LIMIT decides rejection */
    APP_OBSERVER_PREDICTION_TIMEOUT = 4096U, /* warning only; freezes bias until reset */
    APP_OBSERVER_HELD_CORRECTION = 8192U /* v4: weak prior, NOT a fresh angle */
};

typedef struct {
    float estimate_rad, predicted_rad, bias_rad_s, innovation_rad;
    float correction_rad, alpha, quiet_ms;
    uint32_t flags;
} app_observer_debug_t;

extern app_observer_debug_t app_observer_debug;

void app_observer_configure(const app_observer_tuning_t *tuning);
void app_observer_reset(void);
float app_observer_update(const app_observer_tuning_t *tuning,
                          float raw_roll_rad, float roll_rate_rad_s,
                          uint32_t sequence, bool identification_active,
                          bool previous_final_clipped, uint32_t dt_ms);
/* ON returns NAN for hard disagreement/nonfinite faults, NOT timeout alone.
 * Caller must fault on NAN, not substitute raw. SHADOW returns raw for valid
 * inputs. Timeout diagnostics and bias freeze persist until reset/configure. */

#endif
