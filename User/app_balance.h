#ifndef APP_BALANCE_H
#define APP_BALANCE_H

#include "pid.h"

#include <stdint.h>

/* Runtime PID state for debugging. Configure parameters through app_control;
 * init/reset reloads its current tuning and clears PID history. */
extern pid_controller_t app_balance_speed_pid;
extern pid_controller_t app_balance_roll_pid;
extern pid_controller_t app_balance_rate_pid;

/* Last computed references for recorder; valid only when update ran this tick.
 * Owner: control interrupt. Not additional control state. */
typedef struct {
    float roll_ref_rad;
    float rate_ref_rad_s;
    bool valid;
} app_balance_debug_t;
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
void app_balance_reset(void);
/* Positive roll is right lean. Positive wheel speed/torque is about the same
 * body-forward axis: positive torque accelerates the wheel positively and
 * pushes the body toward negative roll. Map hardware signs in the drivers.
 *
 * Returns wheel torque in Nm. The external FOC owns the current loop.
 * target_roll_rad is the calibrated upright trim, not the speed-loop output.
 * Speed PID output_limit bounds only the roll correction. The independent
 * roll_reference_limit_rad bounds the total reference around IMU zero.
 * dt_ms is elapsed time in ms; invalid inputs/time reset state and return NAN.
 * The caller must reject non-finite results before sending actuator commands.
 * All functions run in the control owner context, never concurrently. */
float app_balance_update(const app_balance_input_t *input,
                         float target_roll_rad, uint32_t dt_ms);

#endif
