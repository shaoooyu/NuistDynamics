#include "pid.h"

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
    pid_reset(pid);
}

void pid_reset(pid_controller_t *pid)
{
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->has_previous_error = false;
}

float pid_update(pid_controller_t *pid, float error, float dt_s)
{
    float derivative = 0.0f;
    if (pid->kd != 0.0f && pid->has_previous_error) {
        derivative = pid->kd * (error - pid->previous_error) / dt_s;
    }
    pid->previous_error = error;
    pid->has_previous_error = true;

    const float pd = pid->kp * error + derivative;
    const float step = pid->ki * error * dt_s;
    const float integral = clamp(pid->integral + step, pid->output_limit);
    const float output = pd + integral;
    /* Do not integrate further into output saturation. */
    if (!((output > pid->output_limit && step > 0.0f) ||
          (output < -pid->output_limit && step < 0.0f))) {
        pid->integral = integral;
    }
    return clamp(pd + pid->integral, pid->output_limit);
}
