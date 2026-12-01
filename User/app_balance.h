#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include "pid.h"

#include <stdint.h>

typedef struct {
    float mode, cutoff_hz, correction_limit_rad, slew_rad_s,
          bias_ki, bias_limit_rad_s, motion_gate_rad_s, quiet_ms;
} app_observer_tuning_t;

typedef struct {
    float kp, ki, kd, output_limit;
    float integral_limit, d_cutoff_hz, terms; /* bits P=1 I=2 D=4; D on error */
} app_balance_pid_params_t;

/* Parameter layout also forms the versioned settings payload. */
typedef struct {
    app_balance_pid_params_t loop[3]; /* wheel speed, roll, roll rate */
    float upright_rad;
    float roll_reference_limit_rad;
    struct { float mode, k, w, rate_high, rate_low, cutoff_hz; } dynamic;
    struct { float mode, cutoff_hz; } filter;
    float wheel_limit_rpm;
    /* Appended v6 fields; v5 prefix must remain byte-for-byte compatible. */
    struct { float mode, ki, cutoff_hz, limit_rad, slew_rad_s,
                   rate_gate_rad_s, angle_gate_rad, quiet_ms; } slow;
    app_observer_tuning_t observer;
    /* v10: coordination of the existing slow state, never a second integral. */
    struct { float mode, start_fraction, full_fraction, gain_max, slew_max_rad_s; } momentum;
    /* v11: fixed, screened candidate; only execution mode is configurable. */
    struct { float mode; } lqr;
    /* v12: stationary equilibrium-reference observer; legacy prefix retained. */
    struct { float mode, cutoff_hz, ki, limit_rad, slew_rad_s, residual_limit_rad; } equilibrium;
    /* v13 appended field. 1 preserves candidate 172; larger values are a
     * deliberate state-feedback variant, not a newly solved LQR optimum. */
    float lqr_wheel_scale;
    /* v14: scales (1-memory) and all input gains together; 1 is exact legacy. */
    float lqr_response_scale;
    /* v15: screened fast compensation and moving reference handover modes. */
    float fast_mode, equilibrium_moving_mode;
    /* v16: screened gain/bandwidth pairs; 0 preserves the v15 behavior. */
    float fast_profile;
    /* v17: 0 retains candidate172; 1 selects screened angle/rate feedback.
     * Wheel and response scales remain independent explicit parameters. */
    float lqr_feedback_profile;
} app_balance_tuning_t;

typedef struct { float gain, cutoff_hz; } app_fast_parameters_t;
app_fast_parameters_t app_balance_fast_parameters(const app_balance_tuning_t *c);

typedef struct { float memory, angle, rate, wheel; } app_lqr_coefficients_t;
app_lqr_coefficients_t app_balance_lqr_coefficients(const app_balance_tuning_t *c);

typedef struct {
    float beta_rad, uncompensated_nm, candidate_nm, applied_nm, shadow_total_nm;
    float moving_candidate_rad, moving_rate_rad_s, blend;
    uint32_t flags;
} app_fast_debug_t;
enum {
    APP_FAST_VALID=1U, APP_FAST_SHADOW=2U, APP_FAST_ON=4U,
    APP_FAST_HELD=8U, APP_FAST_LIMIT=16U, APP_FAST_SEEDED=32U,
    APP_FAST_MOVING=64U, APP_FAST_IDENT=128U,
    APP_FAST_MOVE_READY=256U, APP_FAST_MOVE_SHADOW=512U, APP_FAST_MOVE_ON=1024U,
    APP_FAST_MOVE_FALLBACK=2048U, APP_FAST_MOVE_HELD=4096U
};

typedef struct {
    float beta_rad, body_term_rad, wheel_term_rad, residual_rad;
    float target_rad, candidate_rad, applied_rad, wheel_lp_rad_s;
    uint32_t flags;
} app_equilibrium_debug_t;
enum {
    APP_EQ_VALID=1U, APP_EQ_SHADOW=2U, APP_EQ_ON=4U, APP_EQ_READY=8U,
    APP_EQ_UPDATING=16U, APP_EQ_IDENT=32U, APP_EQ_MOTION=64U,
    APP_EQ_SATURATION=128U, APP_EQ_SETTLING=256U, APP_EQ_RANGE=512U,
    APP_EQ_SLEW=1024U, APP_EQ_SOURCE=2048U, APP_EQ_SEEDED=4096U,
    APP_EQ_RESIDUAL_LIMIT=8192U, APP_EQ_RESIDUAL_HELD=16384U,
    APP_EQ_TORQUE_GUARD=32768U, APP_EQ_RESERVE=65536U,
    APP_EQ_MOVING_UPDATE=131072U
};

typedef struct {
    float previous_nm, raw_nm, limited_nm, reference_rad, wheel_rad_s, legacy_nm;
    uint32_t flags;
} app_lqr_debug_t;
enum {
    APP_LQR_VALID=1U, APP_LQR_SHADOW=2U, APP_LQR_ON=4U,
    APP_LQR_CLIPPED=8U, APP_LQR_REFERENCE_CLIPPED=16U, APP_LQR_SEEDED=32U,
    /* legacy_nm is a zero placeholder, not a valid comparison, with this bit. */
    APP_LQR_LEGACY_UNAVAILABLE=64U
};

typedef struct {
    float mean_rpm, trend_rpm_s, positive_margin_rpm, negative_margin_rpm;
    float outward_horizon_s; /* linear trend diagnostic; NAN when unavailable */
    float gain, candidate_rate_rad_s, applied_rate_rad_s;
    uint32_t flags;
} app_momentum_debug_t;
enum {
    APP_MOMENTUM_VALID=1U, APP_MOMENTUM_READY=2U,
    APP_MOMENTUM_SHADOW=4U, APP_MOMENTUM_ON=8U,
    APP_MOMENTUM_PRESSURE=16U, APP_MOMENTUM_COORDINATING=32U,
    APP_MOMENTUM_HELD=64U, APP_MOMENTUM_RANGE=128U,
    APP_MOMENTUM_SLEW=256U, APP_MOMENTUM_SATURATION=512U,
    APP_MOMENTUM_IDENT=1024U, APP_MOMENTUM_MOTION=2048U,
    APP_MOMENTUM_SOURCE=4096U, APP_MOMENTUM_SETTLING=8192U,
    APP_MOMENTUM_OUTWARD=16384U, APP_MOMENTUM_SIGN=32768U
};

/* Runtime PID state for debugging. Change parameters through app_config. */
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
    float nominal_limited_nm, nominal_roll_ref_rad, nominal_rate_ref_rad_s;
    float dynamic_added_nm;
    float dynamic_shadow_nm;
    float dynamic_roll_ref_rad;
    float dynamic_rate_ref_rad_s;
    uint32_t dynamic_flags;
    float slow_applied_rad, slow_next_rad, slow_wheel_rad_s;
    float slow_candidate_nm, slow_quiet_ms;
    uint32_t slow_flags;
    app_momentum_debug_t momentum;
    app_lqr_debug_t lqr;
    app_equilibrium_debug_t equilibrium;
    app_fast_debug_t fast;
} app_balance_debug_t;
enum {
    APP_SLOW_VALID=1U, APP_SLOW_ON=2U, APP_SLOW_UPDATING=4U,
    APP_SLOW_IDENT=8U, APP_SLOW_MOTION=16U, APP_SLOW_SATURATION=32U,
    APP_SLOW_SETTLING=64U, APP_SLOW_LIMIT=128U, APP_SLOW_SLEW=256U
};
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
    /* Supplied by control owner before this tick; baseline recording alone
     * is NOT identification. Previous final saturation is a second guard. */
    bool identification_active;
    bool previous_final_clipped;
    /* Optional slow-loop source selected by owner. Invalid mean freezes the
     * SAME slow state; it never falls back to instantaneous wheel speed. */
    bool moving_reference_selected;
    bool moving_mean_valid;
    bool moving_update_allowed;
    float moving_mean_rad_s;
    /* Fresh rear telemetry, output enabled and no rear fault. Independent of
     * the old 15..60 rpm phase-window validity; never inferred from wheel RPM. */
    bool moving_feedback_valid;
} app_balance_input_t;

/* Balance calculation only. No rear-wheel motion, steering, run permission,
 * HAL, drivers or I/O. Lifecycle is managed by app_control. */
void app_balance_init(void);
/* Single factory configuration shared by boot and explicit reset. */
const app_balance_tuning_t *app_balance_defaults(void);
uint32_t app_balance_revision(void);
/* Owner-context APIs: caller validates parameters and excludes control ticks.
 * Configure copies parameters and clears history; reset only clears history.
 * Main-loop readers use app_storage_get_tuning() for an atomic snapshot. */
void app_balance_configure(const app_balance_tuning_t *tuning);
const app_balance_tuning_t *app_balance_current_tuning(void);
void app_balance_reset(void);
/* Read-only applied modes. All edits go through app_config transactions. */
unsigned app_balance_rate_filter_mode(void);
const char *app_balance_dynamic_blocker(void);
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
