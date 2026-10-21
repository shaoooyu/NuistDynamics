#ifndef APP_TUNING_H
#define APP_TUNING_H

/* Parameter values only, without PID runtime history. Loop order is
 * reaction-wheel speed, body roll, body roll rate. All values use SI units. */
typedef struct {
    float kp;
    float ki;
    float kd;
    float output_limit;
} app_control_pid_params_t;

typedef struct {
    app_control_pid_params_t loop[3];
    float upright_rad;
} app_control_tuning_t;

/* Read only in the control owner context, after app_control_init() has set
 * defaults. Algorithm init/reset reloads these values; successful parameter
 * application invokes reset with interrupts masked. UI/main-loop readers
 * must use app_control_get_tuning() for an atomic snapshot instead. */
const app_control_tuning_t *app_control_current_tuning(void);

#endif
