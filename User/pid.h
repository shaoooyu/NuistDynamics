#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float output_limit;
    float integral;
    float previous_error;
    bool has_previous_error;
    float integral_limit, d_cutoff_hz, derivative, raw_output;
    float d_alpha;
    unsigned terms;
} pid_controller_t;

/* Gains and symmetric output limit must be finite and nonnegative. */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float output_limit);
/* Clear history without changing gains or limits. */
void pid_reset(pid_controller_t *pid);
void pid_advanced(pid_controller_t *pid, float integral_limit, float cutoff_hz, unsigned terms, float dt_s);
/* Caller supplies a valid instance, finite error and finite dt_s > 0 (seconds).
 * Error sign is chosen by the caller. Set ki/kd to zero for P or PI control. */
float pid_update(pid_controller_t *pid, float error, float dt_s);

#endif
