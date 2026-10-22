#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_CONTROL_STOP = 0,
    APP_CONTROL_ARMING,
    APP_CONTROL_BALANCE,
    APP_CONTROL_FAULT
} app_control_mode_t;

typedef enum {
    APP_CONTROL_FAULT_NONE = 0U,
    APP_CONTROL_FAULT_IMU_TIMEOUT = 1U << 0,
    APP_CONTROL_FAULT_MOTOR_TIMEOUT = 1U << 1,
    APP_CONTROL_FAULT_MOTOR_ERROR = 1U << 2,
    APP_CONTROL_FAULT_CONTROL = 1U << 3
} app_control_fault_t;

/* Application state for UI, telemetry and debugging. Sensor and motor data
 * remain in their driver-owned globals. */
extern volatile app_control_mode_t app_control_mode;
extern volatile uint32_t app_control_fault_flags;
/* Last commanded reaction-wheel torque, not measured motor torque. */
extern volatile float app_control_torque_nm;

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
    /* Absolute roll reference bound around IMU zero (rad). loop[0]'s
     * output_limit bounds only the wheel-speed-induced roll correction. */
    float roll_reference_limit_rad;
} app_control_tuning_t;

/* Read only in the control owner context, after app_control_init() has set
 * defaults. Algorithm init/reset reloads these values; successful parameter
 * application invokes reset with interrupts masked. UI/main-loop readers
 * must use app_control_get_tuning() for an atomic snapshot instead. */
const app_control_tuning_t *app_control_current_tuning(void);

/* Main-loop only. Copies are atomic with respect to the control interrupt.
 * Apply rejects invalid values, non-STOP state and a local balance request;
 * success resets PID history and updates the complete set in RAM only. */
void app_control_get_tuning(app_control_tuning_t *tuning);
bool app_control_apply_tuning(const app_control_tuning_t *tuning);
bool app_control_tuning_valid(const app_control_tuning_t *tuning);
/* Main-loop storage transaction: inhibits starts and confirms outputs off.
 * Interrupts remain enabled during Flash I/O. Always pair successful begin
 * with end. Apply during this transaction is owned by the storage caller. */
bool app_control_storage_begin(void);
void app_control_storage_end(void);

/* Owns local balance permission, protection and all actuator outputs. The
 * host command is optional rear-wheel input; app_balance only calculates
 * reaction-wheel torque. */
void app_control_init(void);
/* Main-loop command for the local balance controller.  This request is
 * independent of the host command and the rear wheel.  It is initialized to
 * false at boot; a local key, debugger or future safety supervisor can set it.
 * A false request leaves BALANCE/ARMING and disables all outputs on the next
 * tick. Starts are ignored before init, during storage and in FAULT. */
void app_control_request_balance(bool enable);
/* Requested state, not proof that the controller has reached BALANCE. */
bool app_control_balance_requested(void);
/* Clear a latched balance fault after the local balance request is released.
 * Returns false while running or while a fault is not latched. */
bool app_control_clear_fault(void);
/* Main loop: publish the status snapshot for communication. It does not
 * advance the state machine or write actuator commands. */
void app_control_publish_status(void);
/* TIM7 1 kHz: sole owner of local balance transitions, timeout/protection
 * checks, balance calculation, and best-effort rear-wheel service. */
void app_control_tick(void);

#endif
