#include "app_control.h"
#include "app_balance.h"
#include "app_fault.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_servo.h"
#include "main.h"

volatile app_control_mode_t app_control_mode;
volatile float app_control_torque_nm;
static bool initialized;
static volatile bool parameter_update_active;
static volatile bool balance_requested;
/* Local submission state, not acknowledgement from the FOC. */
static bool reaction_enable_submitted;
static bool rear_enable_submitted;

static void stop_rear_outputs(void)
{
    if (rear_enable_submitted &&
        driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, false)) {
        rear_enable_submitted = false;
    }
    (void)driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL, 0.0f);
    (void)driver_servo_set_angle(0.0f);
}

/* Called repeatedly while stopped/faulted so failed submissions are retried.
 * Return value covers only the reaction wheel; rear shutdown is independent. */
static bool stop_balance_output(void)
{
    bool disabled = true;
    if (reaction_enable_submitted) {
        disabled = driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, false);
        if (disabled) reaction_enable_submitted = false;
    }
    bool zero_sent = driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL, 0.0f);
    app_control_torque_nm = 0.0f;
    return disabled && zero_sent;
}

static bool enable_reaction_wheel(void)
{
    if (!reaction_enable_submitted) {
        reaction_enable_submitted =
            driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, true);
    }
    return reaction_enable_submitted;
}

static void update_rear_outputs(uint32_t now_ms)
{
    bool run = driver_comm_command.valid && driver_comm_command.run &&
        (uint32_t)(now_ms - driver_comm_command.timestamp_ms) <= COMMAND_TIMEOUT_MS;
    if (!run || driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].fault) {
        stop_rear_outputs();
        return;
    }
    if (!rear_enable_submitted) {
        rear_enable_submitted = driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, true);
    }
    (void)driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL,
                                driver_comm_command.rear_motor_speed_rpm);
    (void)driver_servo_set_angle(driver_comm_command.steering_rad);
}

/* One-time transition work. Output retries belong to the periodic paths. */
static void change_mode(app_control_mode_t mode)
{
    if (app_control_mode != mode) {
        app_control_mode = mode;
        app_balance_reset();
    }
}

static void enter_fault(uint32_t fault)
{
    app_fault_raise(fault);
    change_mode(APP_CONTROL_FAULT);
    (void)stop_balance_output();
    stop_rear_outputs();
}

void app_control_init(void)
{
    app_control_mode = APP_CONTROL_STOP;
    app_control_torque_nm = 0.0f;
    reaction_enable_submitted = false;
    rear_enable_submitted = false;
    parameter_update_active = false;
    balance_requested = false;
    app_fault_clear();
    app_balance_init();
    initialized = true;
}

void app_control_request_balance(bool enable)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!enable || (initialized && !parameter_update_active &&
                    app_control_mode != APP_CONTROL_FAULT)) {
        balance_requested = enable;
    }
    __set_PRIMASK(mask);
}

bool app_control_balance_requested(void)
{
    return balance_requested;
}

bool app_control_clear_fault(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool allowed = initialized && app_control_mode == APP_CONTROL_FAULT &&
                   !balance_requested;
    if (allowed) {
        app_fault_clear();
        change_mode(APP_CONTROL_STOP);
    }
    __set_PRIMASK(mask);
    return allowed;
}

bool app_control_begin_parameter_update(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!initialized || parameter_update_active ||
        app_control_mode != APP_CONTROL_STOP || balance_requested) {
        __set_PRIMASK(mask);
        return false;
    }
    parameter_update_active = true;
    __set_PRIMASK(mask);
    bool stopped = stop_balance_output();
    stop_rear_outputs();
    if (!stopped) parameter_update_active = false;
    return stopped;
}

void app_control_end_parameter_update(void)
{
    parameter_update_active = false;
}

void app_control_publish_status(void)
{
    if (!initialized) return;
    driver_comm_status.run = app_control_mode == APP_CONTROL_BALANCE;
    driver_comm_status.roll_rad = driver_imu_data.roll_rad;
    driver_comm_status.reaction_wheel_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm;
    driver_comm_status.rear_motor_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].speed_rpm;
    driver_comm_status.reaction_wheel_torque_nm = app_control_torque_nm;
    driver_comm_status.fault_flags = app_fault_flags;
    driver_comm_status.mode = (uint8_t)app_control_mode;
}

void app_control_tick(void)
{
    if (!initialized || parameter_update_active) return;
    uint32_t now_ms = HAL_GetTick();

    /* Both active states honor stop requests before checking sensor faults. */
    if (!balance_requested && (app_control_mode == APP_CONTROL_ARMING ||
                              app_control_mode == APP_CONTROL_BALANCE)) {
        change_mode(APP_CONTROL_STOP);
    }

    switch (app_control_mode) {
    case APP_CONTROL_STOP: {
        bool stopped = stop_balance_output();
        stop_rear_outputs();
        if (stopped && balance_requested) change_mode(APP_CONTROL_ARMING);
        break;
    }
    case APP_CONTROL_ARMING: {
        uint32_t fault = app_fault_check(now_ms, false);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        if (!enable_reaction_wheel()) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
        if (app_fault_reaction_wheel_ready(now_ms)) change_mode(APP_CONTROL_BALANCE);
        stop_rear_outputs();
        break;
    }
    case APP_CONTROL_BALANCE: {
        uint32_t fault = app_fault_check(now_ms, true);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        app_balance_input_t input = {
            .roll_rad = driver_imu_data.roll_rad,
            .roll_rate_rad_s = driver_imu_data.roll_rate_rad_s,
            .reaction_wheel_speed_rad_s =
                driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm *
                RAD_S_PER_RPM
        };
        app_control_torque_nm = app_balance_update(&input, CONTROL_PERIOD_MS);
        fault = app_fault_check_torque(app_control_torque_nm);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        if (!driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL,
                                     app_control_torque_nm)) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
        update_rear_outputs(now_ms);
        break;
    }
    case APP_CONTROL_FAULT:
    default:
        (void)stop_balance_output();
        stop_rear_outputs();
        break;
    }
}
