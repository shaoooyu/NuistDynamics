#include "app_balance.h"
#include "app_control.h"

#include <math.h>
#include <stddef.h>

pid_controller_t app_balance_speed_pid;
pid_controller_t app_balance_roll_pid;
pid_controller_t app_balance_rate_pid;
app_balance_debug_t app_balance_debug;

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

void app_balance_init(void)
{
    app_balance_reset();
}

void app_balance_reset(void)
{
    app_balance_debug = (app_balance_debug_t){0};
    const app_control_tuning_t *tuning = app_control_current_tuning();
    pid_controller_t *const loops[] = {
        &app_balance_speed_pid, &app_balance_roll_pid, &app_balance_rate_pid
    };
    for (unsigned int i = 0; i < 3U; ++i) {
        const app_control_pid_params_t *p = &tuning->loop[i];
        pid_init(loops[i], p->kp, p->ki, p->kd, p->output_limit);
    }
}

float app_balance_update(const app_balance_input_t *input,
                         float target_roll_rad, uint32_t dt_ms)
{
    if (input == NULL || dt_ms == 0U ||
        !isfinite(target_roll_rad) || !isfinite(input->roll_rad) ||
        !isfinite(input->roll_rate_rad_s) ||
        !isfinite(input->reaction_wheel_speed_rad_s)) {
        app_balance_reset();
        return NAN;
    }

    const float dt_s = (float)dt_ms * 0.001f;
    /* Encoder measures relative speed; the model uses absolute wheel speed. */
    const float wheel_speed = input->reaction_wheel_speed_rad_s +
                              input->roll_rate_rad_s;
    /* Speed loop: zero wheel-speed target -> roll correction. */
    const float roll_trim = pid_update(&app_balance_speed_pid, -wheel_speed, dt_s);
    const float roll_ref = clamp_symmetric(
        target_roll_rad + roll_trim,
        app_control_current_tuning()->roll_reference_limit_rad);

    /* Roll loop: roll error -> body roll-rate reference. */
    const float rate_ref = pid_update(&app_balance_roll_pid,
                                      roll_ref - input->roll_rad, dt_s);
    app_balance_debug.roll_ref_rad = roll_ref;
    app_balance_debug.rate_ref_rad_s = rate_ref;
    app_balance_debug.valid = true;

    /* Actual - reference: wheel torque acts oppositely on the body. Use the
     * gyro directly; no numerical differentiation of the attitude signal. */
    const float rate_error = input->roll_rate_rad_s - rate_ref;
    return pid_update(&app_balance_rate_pid, rate_error, dt_s);
}
