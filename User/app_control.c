#include "app_control.h"

#include "app_balance.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_servo.h"
#include "main.h"
#include "tim.h"

volatile app_control_mode_t app_control_mode;
volatile uint32_t app_control_fault_flags;
volatile float app_control_torque_nm;

static float target_roll_rad;
static bool initialized;
/* Set after each motor's enable command is submitted; cleared after that
 * motor's disable command is submitted. Actual FOC state comes from feedback. */
static bool reaction_wheel_enable_requested;
static bool rear_wheel_enable_requested;

static bool command_is_fresh(uint32_t now_ms)
{
    return driver_comm_command.valid &&
           (uint32_t)(now_ms - driver_comm_command.timestamp_ms) <=
               COMMAND_TIMEOUT_MS;
}

static bool imu_is_fresh(uint32_t now_ms)
{
    return driver_imu_data.valid &&
           (uint32_t)(now_ms - driver_imu_data.timestamp_ms) <=
               IMU_TIMEOUT_MS;
}

static bool motor_is_fresh(driver_motor_id_t id, uint32_t now_ms)
{
    const volatile driver_motor_feedback_t *feedback = &driver_motor_feedback[id];
    return feedback->valid &&
           (uint32_t)(now_ms - feedback->timestamp_ms) <= MOTOR_TIMEOUT_MS;
}

static bool motor_has_fault(driver_motor_id_t id)
{
    return driver_motor_feedback[id].fault;
}

static bool reaction_wheel_is_ready(uint32_t now_ms)
{
    return motor_is_fresh(DRIVER_MOTOR_REACTION_WHEEL, now_ms) &&
           !motor_has_fault(DRIVER_MOTOR_REACTION_WHEEL) &&
           driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].enabled;
}

static bool rear_wheel_is_ready(uint32_t now_ms)
{
    return motor_is_fresh(DRIVER_MOTOR_REAR_WHEEL, now_ms) &&
           !motor_has_fault(DRIVER_MOTOR_REAR_WHEEL) &&
           driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].enabled;
}

static bool run_requested(uint32_t now_ms)
{
    return driver_comm_command.run && command_is_fresh(now_ms);
}

/* True means all required commands were submitted, not acknowledged by FOC. */
static bool disable_outputs(void)
{
    bool disable_ok = true;

    /* Give pending disable commands priority over zero targets. Each motor
     * keeps its own retry state, so an accepted command is not sent again. */
    if (reaction_wheel_enable_requested) {
        if (driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, false)) {
            reaction_wheel_enable_requested = false;
        } else {
            disable_ok = false;
        }
    }
    if (rear_wheel_enable_requested) {
        if (driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, false)) {
            rear_wheel_enable_requested = false;
        } else {
            disable_ok = false;
        }
    }

    bool torque_ok = driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL, 0.0f);
    bool speed_ok = driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL, 0.0f);
    bool servo_ok = driver_servo_set_angle(0.0f);
    app_control_torque_nm = 0.0f;

    return torque_ok && speed_ok && servo_ok && disable_ok;
}

static void enter_fault(uint32_t fault)
{
    app_control_fault_flags |= fault;
    app_control_mode = APP_CONTROL_FAULT;
    (void)disable_outputs(); /* FAULT retries on subsequent control ticks. */
}

static bool enable_outputs(void)
{
    /* Submit each enable command only until it is accepted. This preserves a
     * partial success across retries and lets the fault path disable it. */
    if (!reaction_wheel_enable_requested &&
        driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, true)) {
        reaction_wheel_enable_requested = true;
    }
    if (!rear_wheel_enable_requested &&
        driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, true)) {
        rear_wheel_enable_requested = true;
    }

    return reaction_wheel_enable_requested && rear_wheel_enable_requested;
}

void app_control_init(void)
{
    app_control_mode = APP_CONTROL_STOP;
    app_control_fault_flags = APP_CONTROL_FAULT_NONE;
    target_roll_rad = 0.0f;
    app_control_torque_nm = 0.0f;
    reaction_wheel_enable_requested = false;
    rear_wheel_enable_requested = false;
    initialized = true;
    app_balance_init();
}

void app_control_publish_status(void)
{
    if (!initialized) {
        return;
    }

    /* The communication driver serializes this snapshot on the next SPI
     * transaction. */
    driver_comm_status.run = app_control_mode == APP_CONTROL_BALANCE;
    driver_comm_status.roll_rad = driver_imu_data.roll_rad;
    driver_comm_status.reaction_wheel_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm;
    driver_comm_status.rear_motor_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].speed_rpm;
    driver_comm_status.reaction_wheel_torque_nm =
        app_control_torque_nm;
    driver_comm_status.fault_flags = app_control_fault_flags;
    driver_comm_status.mode = (uint8_t)app_control_mode;
}

void app_control_tick(void)
{
    uint32_t now_ms;
    app_balance_input_t balance_input;
    float rear_target_speed_rpm;

    if (!initialized) {
        return;
    }

    now_ms = HAL_GetTick();

    if (app_control_mode != APP_CONTROL_STOP && !command_is_fresh(now_ms)) {
        enter_fault(APP_CONTROL_FAULT_COMMAND_TIMEOUT);
    }

    switch (app_control_mode) {
    case APP_CONTROL_STOP:
        app_balance_reset();
        if (!disable_outputs()) {
            break; /* Retry next tick before accepting another start. */
        }
        if (run_requested(now_ms)) {
            app_control_mode = APP_CONTROL_ARMING;
        }
        break;

    case APP_CONTROL_ARMING:
        if (!run_requested(now_ms)) {
            (void)disable_outputs(); /* STOP retries if submission fails. */
            app_control_mode = APP_CONTROL_STOP;
            break;
        }
        if (!imu_is_fresh(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_IMU_TIMEOUT);
            break;
        }
        if ((!reaction_wheel_enable_requested ||
             !rear_wheel_enable_requested) &&
            !enable_outputs()) {
            enter_fault(APP_CONTROL_FAULT_CONTROL);
            break;
        }
        if (motor_has_fault(DRIVER_MOTOR_REACTION_WHEEL) ||
            motor_has_fault(DRIVER_MOTOR_REAR_WHEEL)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_ERROR);
            break;
        }
        /* The real driver publishes enabled=true after FOC acknowledgement.
         * Upright-angle checking is added after the IMU calibration is known. */
        if (reaction_wheel_is_ready(now_ms) &&
            rear_wheel_is_ready(now_ms)) {
            app_control_mode = APP_CONTROL_BALANCE;
            app_balance_reset();
        }
        break;

    case APP_CONTROL_BALANCE:
        if (!run_requested(now_ms)) {
            (void)disable_outputs(); /* STOP retries if submission fails. */
            app_control_mode = APP_CONTROL_STOP;
            app_balance_reset();
            break;
        }
        if (!imu_is_fresh(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_IMU_TIMEOUT);
            break;
        }
        if (motor_has_fault(DRIVER_MOTOR_REACTION_WHEEL)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_ERROR);
            break;
        }
        if (motor_has_fault(DRIVER_MOTOR_REAR_WHEEL)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_ERROR);
            break;
        }
        if (!reaction_wheel_is_ready(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_TIMEOUT);
            break;
        }
        if (!rear_wheel_is_ready(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_TIMEOUT);
            break;
        }

        balance_input.roll_rad = driver_imu_data.roll_rad;
        balance_input.roll_rate_rad_s = driver_imu_data.roll_rate_rad_s;
        balance_input.reaction_wheel_speed_rad_s =
            driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm *
            RAD_S_PER_RPM;
        app_control_torque_nm = app_balance_update(&balance_input,
                                                   target_roll_rad,
                                                   CONTROL_PERIOD_MS);
        rear_target_speed_rpm = driver_comm_command.rear_motor_speed_rpm;

        if (!driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL,
                                     app_control_torque_nm) ||
            !driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL,
                                    rear_target_speed_rpm) ||
            !driver_servo_set_angle(driver_comm_command.steering_rad)) {
            enter_fault(APP_CONTROL_FAULT_CONTROL);
        }
        break;

    case APP_CONTROL_FAULT:
    default:
        (void)disable_outputs();
        break;
    }

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim7) {
        app_control_tick();
    }
}
