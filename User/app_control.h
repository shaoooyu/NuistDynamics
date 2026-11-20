#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_CONTROL_STOP = 0,
    APP_CONTROL_ARMING,
    APP_CONTROL_BALANCE,
    APP_CONTROL_FAULT,
    APP_CONTROL_PREPARING, /* Explicit FOC calibration, never auto-starts balance. */
    APP_CONTROL_REAR_TEST /* Independent bench operation; flywheel stays disabled. */
} app_control_mode_t;

/* Request admission is shared by the buttons and console. Readiness for
 * BALANCE is separate: ARMING still waits for fresh feedback and checks guards. */
typedef enum {
    APP_REQUEST_OK, APP_REQUEST_NOT_INITIALIZED, APP_REQUEST_PARAMETER_UPDATE,
    APP_REQUEST_RUN_ACTIVE, APP_REQUEST_WRONG_MODE, APP_REQUEST_MOTOR_BUSY,
    APP_REQUEST_NOT_STOPPED, APP_REQUEST_NOT_PREPARED, APP_REQUEST_DRIVER_REJECTED,
    APP_REQUEST_DYNAMIC_CONFIG
} app_control_request_result_t;
enum {
    APP_START_MODE = 1U, APP_START_REQUEST = 2U, APP_START_PREPARED = 4U,
    APP_START_OUTPUT = 8U, APP_START_IMU = 16U, APP_START_FEEDBACK = 32U,
    APP_START_MOTOR_FAULT = 64U, APP_START_ANGLE = 128U,
    APP_START_SPEED = 256U, APP_START_FAULT = 512U
};
typedef struct {
    uint32_t blockers;
    app_control_request_result_t request_result;
    float roll_error_rad, wheel_rpm;
} app_control_start_check_t;
/* Read-only readiness snapshot; ARMING always rechecks actual conditions. */
void app_control_check_start(app_control_start_check_t *check);

extern volatile app_control_mode_t app_control_mode;
/* Last commanded reaction-wheel torque, not measured torque. */
extern volatile float app_control_torque_nm;

typedef struct {
    bool speed_valid;
    float speed_positive, speed_negative, command_positive, command_negative;
    uint32_t base_continuous_ms, base_total_ms, final_continuous_ms, final_total_ms;
} app_control_margin_t;
app_control_margin_t app_control_margins(void);
/* Independent, full-control-rate accounting at the periodic summing point.
 * Survives recorder resets and STOP, freezes at the first observed rear fault,
 * starts a new epoch only when entering BALANCE. Not measured motor torque. */
typedef struct {
    uint32_t epoch_ms, nonzero_ticks, first_nonzero_ms, rear_fault_ms;
    float peak_nm;
} app_control_periodic_audit_t;
app_control_periodic_audit_t app_control_periodic_audit(void);
void app_control_init(void);
/* Requests return APP_REQUEST_OK (zero) on acceptance, otherwise a reason. */
app_control_request_result_t app_control_request_prepare(void);
/* Main-loop request, independent of host/rear-wheel commands. Starts require
 * a prepared, stopped FOC and no parameter update. A stop also cancels INIT.
 * Acceptance does not mean the FOC has started or stopped.
 * Stop requests are always accepted. */
app_control_request_result_t app_control_request_balance(bool enable);
bool app_control_balance_requested(void);
/* Rear bench commands, main-loop only. Torque pulses require confirmed ARM,
 * use motor-shaft N*m, last 1..MOTOR_REAR_TEST_MAX_MS, and end with STOP.
 * Returned strings are stable console error codes; NULL means accepted. */
const char *app_control_rear_prepare(void);
const char *app_control_rear_arm(void);
const char *app_control_rear_torque(float torque_nm, uint32_t duration_ms);
/* FOC-local speed control: duration_ms=0 runs until stopped; nonzero is timed.
 * STOP starts rear-only operation;
 * BALANCE keeps the flywheel running. Requires INIT, auto-ARM_SPEED.
 * Zero rpm actively regulates to zero; rear stop disables the power stage. */
const char *app_control_rear_speed(float rpm, uint32_t duration_ms);
/* Shared UI/console setpoint, retained across stops until reboot. Updating it
 * changes an active local speed command without extending its duration. */
const char *app_control_rear_set_target(float rpm);
typedef struct {
    bool speed_active, ready, serial, host_inhibited, continuous;
    float target_rpm, setpoint_rpm;
} app_control_rear_status_t;
app_control_rear_status_t app_control_rear_status(void);
const char *app_control_rear_clear(void);
void app_control_rear_stop(void);
/* Main-loop only, after withdrawing the start request. May also be used in
 * STOP to recover a motor/CAN fault; it never auto-starts. */
app_control_request_result_t app_control_clear_fault(void);

/* Main-loop parameter-update guard used by app_storage: verify STOP with no
 * start request and fresh output-off acknowledgement; inhibit starts/control ticks.
 * A true return must be paired with end, including on Flash errors.
 * Interrupts remain enabled. This module does not own parameters or Flash. */
/* 开始时请求中心；返回true仅表示请求接受，不表示机械回中。
 * 结束后中心预装请求额外保持至少20ms，普通STOP无此附加保持。 */
bool app_control_begin_parameter_update(void);
void app_control_end_parameter_update(void);

/* Main-loop publication of a consistent local status snapshot; no I/O. */
void app_control_publish_status(void);
/* TIM7, every CONTROL_PERIOD_MS (currently 2 ms). */
void app_control_tick(void);

#endif
