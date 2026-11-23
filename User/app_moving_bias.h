#ifndef APP_MOVING_BIAS_H
#define APP_MOVING_BIAS_H
#include "app_balance.h"

/* Estimator has no actuator output. The balance kernel owns the sole actual
 * slow integral; v2/v3 telemetry mirrors that state after its update. */
enum {
    APP_BIAS_ENABLED=1U, APP_BIAS_LP_VALID=2U, APP_BIAS_CYCLE_VALID=4U,
    APP_BIAS_INTEGRATING=8U, APP_BIAS_REAR_OFF=16U, APP_BIAS_REAR_INVALID=32U,
    APP_BIAS_SPEED_RANGE=64U, APP_BIAS_SETTLING=128U, APP_BIAS_WARMUP=256U,
    APP_BIAS_GUARDED=512U, APP_BIAS_GATE_CLOSED=1024U, APP_BIAS_SLEW=2048U,
    APP_BIAS_LIMIT=4096U, APP_BIAS_BAD_TIME=8192U, APP_BIAS_OVERFLOW=16384U,
    APP_BIAS_SLOW_OFF=32768U, APP_BIAS_BAD_INPUT=65536U,
    APP_BIAS_CONTROL_SELECTED=131072U, APP_BIAS_CONTROL_ON=262144U,
    APP_BIAS_TRACKING=524288U,
    APP_BIAS_REAR_FAULT=1048576U, APP_BIAS_OUTPUT_OFF=2097152U,
    APP_BIAS_TRACKING_HOLD=4194304U, APP_BIAS_WINDOW_OLD=8388608U
};
typedef struct {
    bool rear_enabled, rear_valid, guarded, proposal_allowed;
    /* v3: observation validity is independent of driver permission/fault.
     * rear_enabled is the requested operation; output_enabled is measured. */
    bool rear_output_enabled, rear_fault;
    /* Actual and target use the same signed rear shaft axis, not tyre speed. */
    float rear_rpm, target_rpm, wheel_rad_s, actual_reference_rad;
} app_moving_bias_input_t;
typedef struct {
    float mean_rad_s, continuous_lp_rad_s, window_s, covered_turns;
    /* v1: independent shadow reference/delta and available rate.
     * v2: shared slow next state, admitted rate, next-minus-applied when ON.
     * CONTROL_ON distinguishes actual control from slow shadow. */
    float proposal_rate_rad_s, proposal_delta_rad, proposal_reference_rad;
    uint32_t flags, resets;
} app_moving_bias_debug_t;
extern app_moving_bias_debug_t app_moving_bias_debug;
/* Control owner only; no HAL, motor, parameter writes or capture dependency. */
void app_moving_bias_reset(void);
void app_moving_bias_update(const app_moving_bias_input_t *input,
                            const app_balance_tuning_t *tuning, uint32_t dt_ms);
/* Complete current mean AND integration permission. A tracking hold leaves
 * the mean and history intact; a missing/old mean is never integrated. */
bool app_moving_bias_update_allowed(void);
/* v2 only: current guards invalidate history immediately, and record the
 * shared balance state (next-minus-applied), never an independent integrator. */
void app_moving_bias_feedback(const app_balance_debug_t *balance, bool guarded);
#endif
