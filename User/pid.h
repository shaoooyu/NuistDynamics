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
} pid_controller_t;

/* Gains and symmetric output limit must be finite and nonnegative. */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd,
              float output_limit);
/* Clear history without changing gains or limits. */
void pid_reset(pid_controller_t *pid);
/* Caller supplies a valid instance, finite error and finite dt_s > 0 (seconds).
 * Error sign is chosen by the caller. Set ki/kd to zero for P or PI control. */
float pid_update(pid_controller_t *pid, float error, float dt_s);

#endif
