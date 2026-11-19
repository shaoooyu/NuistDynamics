#ifndef APP_PERIODIC_H
#define APP_PERIODIC_H
#include <stdint.h>
#include <stdbool.h>
typedef struct { float mode, damping, limit_nm; } app_periodic_tuning_t;
enum {
    APP_PERIODIC_ENABLED=1U, APP_PERIODIC_LEARNING=2U, APP_PERIODIC_VALID=4U,
    APP_PERIODIC_READY=8U, APP_PERIODIC_ON=16U, APP_PERIODIC_GATED=32U,
    APP_PERIODIC_LIMIT=64U, APP_PERIODIC_PROJECTED=128U,
    APP_PERIODIC_TRANSFER=256U, APP_PERIODIC_BAD_INPUT=512U
};
typedef struct {
    bool eligible;
    float rear_rpm, target_rpm, angle_rad, rate_raw_rad_s, rate_filtered_rad_s;
    float base_nm, torque_limit_nm;
} app_periodic_input_t;
typedef struct {
    float phase_rad, angle_rad, rate_rad_s, transfer_angle_rad;
    float candidate_nm, applied_nm, prediction_error_ratio;
    uint32_t flags, cycles;
} app_periodic_debug_t;
extern app_periodic_debug_t app_periodic_debug;
void app_periodic_reset(void);
/* Single control owner; no IO. Returns zero in off/shadow and for invalid input.
 * ON is bounded extra damping, NOT angle subtraction or inverse-plant feedforward. */
float app_periodic_update(const app_periodic_tuning_t *tuning,
                          const app_periodic_input_t *input, uint32_t dt_ms);
#endif
