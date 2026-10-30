#include "app_balance.h"
#include "config.h"

#include <math.h>
#include <stddef.h>

pid_controller_t app_balance_speed_pid;
pid_controller_t app_balance_roll_pid;
pid_controller_t app_balance_rate_pid;
app_balance_debug_t app_balance_debug;
static app_balance_tuning_t current_tuning;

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
    const app_balance_tuning_t defaults = {
        .loop = {
            {0.0f, 0.0f, 0.0f, 0.0523598776f}, /* Wheel-speed correction: 3 deg. */
            {0.0f, 0.0f, 0.0f, 0.5f},
            {0.0f, 0.0f, 0.0f, MOTOR_TORQUE_LIMIT_NM}
        },
        .upright_rad = 0.0f,
        .roll_reference_limit_rad = 0.0523598776f
    };
    app_balance_configure(&defaults);
}

const app_balance_tuning_t *app_balance_current_tuning(void)
{
    return &current_tuning;
}

void app_balance_configure(const app_balance_tuning_t *tuning)
{
    current_tuning = *tuning;
    /* Match anti-windup to the actual calibrated actuator limit, including
     * profiles saved before the FOC current limit was known. */
    current_tuning.loop[2].output_limit =
        fminf(current_tuning.loop[2].output_limit, MOTOR_TORQUE_LIMIT_NM);
    app_balance_debug = (app_balance_debug_t){0};
    pid_controller_t *const loops[] = {
        &app_balance_speed_pid, &app_balance_roll_pid, &app_balance_rate_pid
    };
    for (unsigned int i = 0; i < 3U; ++i) {
        const app_balance_pid_params_t *p = &current_tuning.loop[i];
        pid_init(loops[i], p->kp, p->ki, p->kd, p->output_limit);
    }
}

void app_balance_reset(void)
{
    app_balance_debug = (app_balance_debug_t){0};
    pid_reset(&app_balance_speed_pid);
    pid_reset(&app_balance_roll_pid);
    pid_reset(&app_balance_rate_pid);
}

float app_balance_update(const app_balance_input_t *input,
                         uint32_t dt_ms)
{
    if (input == NULL || dt_ms == 0U ||
        !isfinite(input->roll_rad) ||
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
        current_tuning.upright_rad + roll_trim,
        current_tuning.roll_reference_limit_rad);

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
