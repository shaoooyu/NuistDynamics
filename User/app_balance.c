#include "app_balance.h"
#include "config.h"

#include <math.h>
#include <stddef.h>
#include <stdatomic.h>

pid_controller_t app_balance_speed_pid;
pid_controller_t app_balance_roll_pid;
pid_controller_t app_balance_rate_pid;
app_balance_debug_t app_balance_debug;
static app_balance_tuning_t tuning_buffers[2];
static _Atomic(app_balance_tuning_t *) published_tuning=&tuning_buffers[0];
#define current_tuning (*atomic_load_explicit(&published_tuning,memory_order_acquire))
static uint32_t revision;
uint32_t app_balance_revision(void) { return revision; }
static float filter_b, filter_a, dynamic_b, dynamic_a;
#define rate_filter_mode ((unsigned)current_tuning.filter.mode)
#define dynamic_mode ((unsigned)current_tuning.dynamic.mode)
#if APP_DYNAMIC_ENABLE
static float dynamic_previous_input, dynamic_previous_output;
#endif
static bool dynamic_initialized;
#if APP_RATE_FILTER_ENABLE
static float filter_previous_raw, filter_previous_output;
#endif
static bool filter_initialized;
unsigned app_balance_rate_filter_mode(void) { return rate_filter_mode; }
unsigned app_balance_dynamic_mode(void) { return dynamic_mode; }
const char *app_balance_dynamic_blocker(void)
{
    if (!APP_DYNAMIC_ENABLE) return "DYNAMIC_DISABLED";
    if (rate_filter_mode != 2U) return "LP8_ON_REQUIRED";
    for (unsigned i = 0; i < 3U; ++i) {
        const app_balance_pid_params_t *p = &current_tuning.loop[i];
        if (!isfinite(p->kp) || !isfinite(p->ki) || !isfinite(p->kd))
            return "INVALID_PID";
        if (!isfinite(p->output_limit) || p->output_limit <= 0.0f)
            return "INVALID_LIMIT";
    }
    if (!isfinite(current_tuning.upright_rad) ||
        !isfinite(current_tuning.roll_reference_limit_rad) ||
        current_tuning.roll_reference_limit_rad <= 0.0f) return "INVALID_REFERENCE";
    return NULL;
}

static float clamp_symmetric(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

const app_balance_tuning_t *app_balance_defaults(void)
{
    static const app_balance_tuning_t defaults = {
        .loop = {
            {.kp=0.000035f, .output_limit=0.0523598776f, .integral_limit=0.0523598776f, .terms=7}, /* Wheel-speed correction: 3 deg. */
            {.kp=11.765f, .output_limit=0.5f, .integral_limit=0.5f, .terms=7},
            {.kp=8.5f, .output_limit=MOTOR_TORQUE_LIMIT_NM, .integral_limit=MOTOR_TORQUE_LIMIT_NM, .terms=7}
        },
        .upright_rad = 0.0f,
        .roll_reference_limit_rad = 0.0523598776f,
        .dynamic = {APP_DYNAMIC_DEFAULT_MODE,100,0.0036414f,8,10.5f,1.5f},
        .filter = {APP_RATE_FILTER_DEFAULT_MODE,8}, .wheel_limit_rpm=WHEEL_TRIP_SPEED_RPM,
    };
    return &defaults;
}

void app_balance_init(void)
{
    app_balance_configure(app_balance_defaults());
}

const app_balance_tuning_t *app_balance_current_tuning(void)
{
    return &current_tuning;
}

void app_balance_configure(const app_balance_tuning_t *tuning)
{
    filter_initialized = false;
    dynamic_initialized = false;
    app_balance_tuning_t *next=(&current_tuning==&tuning_buffers[0]) ? &tuning_buffers[1] : &tuning_buffers[0];
    *next=*tuning;
    float t = tanf(3.14159265359f * tuning->filter.cutoff_hz * CONTROL_PERIOD_MS * .001f);
    filter_b=t/(1+t); filter_a=(1-t)/(1+t);
    t = tanf(3.14159265359f * tuning->dynamic.cutoff_hz * CONTROL_PERIOD_MS * .001f);
    dynamic_b=t/(1+t); dynamic_a=(1-t)/(1+t);
    app_balance_debug = (app_balance_debug_t){0};
    pid_controller_t *const loops[] = {
        &app_balance_speed_pid, &app_balance_roll_pid, &app_balance_rate_pid
    };
    for (unsigned int i = 0; i < 3U; ++i) {
        const app_balance_pid_params_t *p = &next->loop[i];
        pid_init(loops[i], p->kp, p->ki, p->kd, p->output_limit);
        pid_advanced(loops[i], p->integral_limit, p->d_cutoff_hz, (unsigned)p->terms, CONTROL_PERIOD_MS*.001f);
    }
    atomic_store_explicit(&published_tuning,next,memory_order_release);
    ++revision;
}

void app_balance_reset(void)
{
    filter_initialized = false;
    dynamic_initialized = false;
    app_balance_debug = (app_balance_debug_t){0};
    pid_reset(&app_balance_speed_pid);
    pid_reset(&app_balance_roll_pid);
    pid_reset(&app_balance_rate_pid);
}

float app_balance_update(const app_balance_input_t *input,
                         uint32_t dt_ms)
{
    const app_balance_tuning_t *c=app_balance_current_tuning();
    if (input == NULL || dt_ms != CONTROL_PERIOD_MS ||
        (dynamic_mode && app_balance_dynamic_blocker() != NULL) ||
        !isfinite(input->roll_rad) ||
        !isfinite(input->roll_rate_rad_s) ||
        !isfinite(input->reaction_wheel_speed_rad_s)) {
        app_balance_reset();
        return NAN;
    }

    const float dt_s = (float)dt_ms * 0.001f;
    float filtered = input->roll_rate_rad_s;
#if APP_RATE_FILTER_ENABLE
    if (rate_filter_mode) {
        if (filter_initialized) {
            /* H(z)=b*(1+z^-1)/(1-a*z^-1), fc=8 Hz, fs=500 Hz.
             * Seed from current measurement to avoid a startup step. */
            filtered = filter_b * input->roll_rate_rad_s +
                       filter_b * filter_previous_raw +
                       filter_a * filter_previous_output;
        }
        if (!isfinite(filtered)) { app_balance_reset(); return NAN; }
        filter_previous_raw = input->roll_rate_rad_s;
        filter_previous_output = filtered;
        filter_initialized = true;
    }
#endif
    app_balance_debug.rate_filtered_rad_s = filtered;
    app_balance_debug.rate_filter_valid = rate_filter_mode != 0U && filter_initialized;
    /* Encoder measures relative speed; the model uses absolute wheel speed. */
    const float wheel_speed = input->reaction_wheel_speed_rad_s +
                              input->roll_rate_rad_s;
    /* Speed loop: zero wheel-speed target -> roll correction. */
    const float roll_trim = pid_update(&app_balance_speed_pid, -wheel_speed, dt_s);
    const float roll_ref = clamp_symmetric(
        c->upright_rad + roll_trim,
        c->roll_reference_limit_rad);

    /* Roll loop: roll error -> body roll-rate reference. */
    const float rate_ref = pid_update(&app_balance_roll_pid,
                                      roll_ref - input->roll_rad, dt_s);
    app_balance_debug.roll_ref_rad = roll_ref;
    app_balance_debug.rate_ref_rad_s = rate_ref;
    app_balance_debug.valid = true;

    /* Actual - reference: wheel torque acts oppositely on the body. Only the
     * gyro feedback branch is optionally filtered, never the rate reference. */
    const float rate_error = (rate_filter_mode == 2U ? filtered : input->roll_rate_rad_s) - rate_ref;
    const float nominal = pid_update(&app_balance_rate_pid, rate_error, dt_s);
    if (!isfinite(roll_trim) || !isfinite(rate_ref) || !isfinite(nominal)) { app_balance_reset(); return NAN; }
    app_balance_debug.nominal_raw_nm = app_balance_rate_pid.raw_output;
    app_balance_debug.nominal_limited_nm = nominal;
    app_balance_debug.nominal_roll_ref_rad = roll_ref;
    app_balance_debug.nominal_rate_ref_rad_s = rate_ref;
#if APP_DYNAMIC_ENABLE
    if (dynamic_mode) {
        uint32_t flags = APP_DYNAMIC_VALID;
        float slow = filtered;
        if (dynamic_initialized) {
            slow = dynamic_b * (filtered + dynamic_previous_input) +
                   dynamic_a * dynamic_previous_output;
        } else flags |= APP_DYNAMIC_SEEDED;
        dynamic_previous_input = filtered;
        dynamic_previous_output = slow;
        dynamic_initialized = true;

        /* Use a separate cascade with the SAME physical reference limits.
         * A raw delta added outside the cascade would bypass those limits.
         * Nominal PIDs still run unchanged in shadow, and are not re-tuned. */
        const float trim_raw = -(c->dynamic.w / c->dynamic.k) * wheel_speed;
        const float trim = clamp_symmetric(trim_raw, c->loop[0].output_limit);
        const float roll_raw = c->upright_rad + trim;
        const float dyn_roll_ref = clamp_symmetric(roll_raw, c->roll_reference_limit_rad);
        const float rate_raw = (c->dynamic.k / c->dynamic.rate_high) *
                               (dyn_roll_ref - input->roll_rad);
        const float dyn_rate_ref = clamp_symmetric(rate_raw, c->loop[1].output_limit);
        const float raw = c->dynamic.rate_high * (filtered - dyn_rate_ref) + (c->dynamic.rate_low-c->dynamic.rate_high) * slow;
        const float candidate = clamp_symmetric(raw, c->loop[2].output_limit);
        const float nominal_raw = app_balance_rate_pid.raw_output;
        const float added = raw - nominal_raw;
        if (!isfinite(wheel_speed) || !isfinite(slow) || !isfinite(nominal_raw) ||
            !isfinite(raw) || !isfinite(added)) { app_balance_reset(); return NAN; }
        if (trim != trim_raw) flags |= APP_DYNAMIC_TRIM_CLIPPED;
        if (dyn_roll_ref != roll_raw) flags |= APP_DYNAMIC_ROLL_CLIPPED;
        if (dyn_rate_ref != rate_raw) flags |= APP_DYNAMIC_RATE_CLIPPED;
        if (candidate != raw) flags |= APP_DYNAMIC_TORQUE_CLIPPED;
        if (nominal != nominal_raw) flags |= APP_DYNAMIC_NOMINAL_CLIPPED;
        app_balance_debug.rate_slow_rad_s = slow;
        app_balance_debug.nominal_raw_nm = nominal_raw;
        app_balance_debug.dynamic_added_nm = added;
        app_balance_debug.dynamic_shadow_nm = candidate;
        app_balance_debug.dynamic_roll_ref_rad = dyn_roll_ref;
        app_balance_debug.dynamic_rate_ref_rad_s = dyn_rate_ref;
        app_balance_debug.dynamic_flags = flags;
        if (dynamic_mode == 2U) {
            app_balance_debug.roll_ref_rad = dyn_roll_ref;
            app_balance_debug.rate_ref_rad_s = dyn_rate_ref;
            return candidate;
        }
    }
#endif
    return nominal;
}
