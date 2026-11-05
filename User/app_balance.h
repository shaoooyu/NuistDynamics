#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include "pid.h"

#include <stdint.h>

typedef struct {
    float kp, ki, kd, output_limit;
} app_balance_pid_params_t;

/* Parameter layout also forms the versioned settings payload. */
typedef struct {
    app_balance_pid_params_t loop[3]; /* wheel speed, roll, roll rate */
    float upright_rad;
    float roll_reference_limit_rad;
} app_balance_tuning_t;

/* Runtime PID state for debugging. Change parameters through app_storage. */
extern pid_controller_t app_balance_speed_pid;
extern pid_controller_t app_balance_roll_pid;
extern pid_controller_t app_balance_rate_pid;

/* Last computed references for recorder; valid only when update ran this tick.
 * Owner: control interrupt. Not additional control state. */
typedef struct {
    float roll_ref_rad;
    float rate_ref_rad_s;
    float rate_filtered_rad_s;
    bool rate_filter_valid;
    bool valid;
    /* Candidate diagnostics, valid only with APP_DYNAMIC_VALID. Torques here
     * exclude identification injection. Added = candidate raw - nominal raw. */
    float rate_slow_rad_s;
    float nominal_raw_nm;
    float dynamic_added_nm;
    float dynamic_shadow_nm;
    float dynamic_roll_ref_rad;
    float dynamic_rate_ref_rad_s;
    uint32_t dynamic_flags;
} app_balance_debug_t;
enum {
    APP_DYNAMIC_VALID = 1U, APP_DYNAMIC_TRIM_CLIPPED = 2U,
    APP_DYNAMIC_ROLL_CLIPPED = 4U, APP_DYNAMIC_RATE_CLIPPED = 8U,
    APP_DYNAMIC_TORQUE_CLIPPED = 16U, APP_DYNAMIC_NOMINAL_CLIPPED = 32U,
    APP_DYNAMIC_SEEDED = 64U
};
extern app_balance_debug_t app_balance_debug;

typedef struct {
    float roll_rad;
    float roll_rate_rad_s;
    /* Wheel speed relative to the body, rad/s. Assumes direct drive; any
     * gearing and encoder sign conversion must be handled by the caller. */
    float reaction_wheel_speed_rad_s;
} app_balance_input_t;

/* Balance calculation only. No rear-wheel motion, steering, run permission,
 * HAL, drivers or I/O. Lifecycle is managed by app_control. */
void app_balance_init(void);
/* Owner-context APIs: caller validates parameters and excludes control ticks.
 * Configure copies parameters and clears history; reset only clears history.
 * Main-loop readers use app_storage_get_tuning() for an atomic snapshot. */
void app_balance_configure(const app_balance_tuning_t *tuning);
const app_balance_tuning_t *app_balance_current_tuning(void);
void app_balance_reset(void);
/* Owner-context only: console must exclude control and verify stopped output
 * and inactive capture. 0 bypass, 1 shadow, 2 active; not persisted. */
bool app_balance_set_rate_filter(unsigned mode);
unsigned app_balance_rate_filter_mode(void);
/* Same owner/STOP requirements as the LP8 selector. Nonzero mode uses a
 * fixed candidate; saved PID remains the nominal controller for off/shadow.
 * Returns a reason if LP8/pure-P/finite limits are unsuitable, NULL if ready. */
const char *app_balance_dynamic_blocker(void);
bool app_balance_set_dynamic(unsigned mode);
unsigned app_balance_dynamic_mode(void);
/* Positive roll is right lean. Positive wheel speed/torque is about the same
 * body-forward axis: positive torque accelerates the wheel positively and
 * pushes the body toward negative roll. Map hardware signs in the drivers.
 *
 * Returns wheel torque in Nm. The external FOC owns the current loop.
 * The calibrated upright trim is supplied by app_balance_configure().
 * Speed PID output_limit bounds only the roll correction. The independent
 * roll_reference_limit_rad bounds the total reference around IMU zero.
 * dt_ms is elapsed time in ms; invalid inputs/time reset state and return NAN.
 * The caller must reject non-finite results before sending actuator commands.
 * All functions run in the control owner context, never concurrently. */
float app_balance_update(const app_balance_input_t *input,
                         uint32_t dt_ms);

#endif
