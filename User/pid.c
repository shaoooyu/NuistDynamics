#include "pid.h"
#include <math.h>

static float clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float output_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_limit = output_limit;
    pid->integral_limit = output_limit;
    pid->d_cutoff_hz = 0; pid->d_alpha = 1; pid->terms = 7;
    pid_reset(pid);
}

void pid_reset(pid_controller_t *pid)
{
    pid->derivative = pid->raw_output = 0;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->has_previous_error = false;
}

void pid_advanced(pid_controller_t *pid, float integral_limit, float cutoff_hz, unsigned terms, float dt_s)
{
    pid->integral_limit = integral_limit; pid->d_cutoff_hz = cutoff_hz; pid->terms = terms;
    pid->d_alpha = cutoff_hz > 0 ? 1.0f-expf(-6.28318530718f*cutoff_hz*dt_s) : 1.0f;
}

float pid_update(pid_controller_t *pid, float error, float dt_s)
{
    if (!isfinite(error) || !isfinite(dt_s) || dt_s <= 0 ||
        !isfinite(pid->kp) || !isfinite(pid->ki) || !isfinite(pid->kd) ||
        !isfinite(pid->output_limit) || pid->output_limit < 0 ||
        !isfinite(pid->integral_limit) || pid->integral_limit < 0) { pid_reset(pid); return NAN; }
    float derivative = 0.0f;
    if ((pid->terms & 4U) && pid->kd != 0.0f && pid->has_previous_error) {
        derivative = pid->kd * (error - pid->previous_error) / dt_s;
    }
    pid->derivative += pid->d_alpha * (derivative - pid->derivative);
    pid->previous_error = error;
    pid->has_previous_error = true;

    const float pd = ((pid->terms & 1U) ? pid->kp * error : 0) + pid->derivative;
    const float step = (pid->terms & 2U) ? pid->ki * error * dt_s : 0;
    const float integral = clamp(pid->integral + step, pid->integral_limit);
    const float output = pd + integral;
    /* Do not integrate further into output saturation. */
    if (!((output > pid->output_limit && step > 0.0f) ||
          (output < -pid->output_limit && step < 0.0f))) {
        pid->integral = integral;
    }
    pid->raw_output = pd + pid->integral;
    if (!isfinite(pid->raw_output)) { pid_reset(pid); return NAN; }
    return clamp(pid->raw_output, pid->output_limit);
}
