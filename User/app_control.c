#include "app_control.h"

#include "app_balance.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_servo.h"
#include "main.h"

#include <math.h>
#include <stddef.h>

volatile app_control_mode_t app_control_mode;
volatile uint32_t app_control_fault_flags;
volatile float app_control_torque_nm;

/* Conservative defaults; gains and torque limit await plant tuning. */
static const app_control_tuning_t default_tuning = {
    .loop = {
        {0.0f, 0.0f, 0.0f, 0.0523598776f}, /* 3 deg */
        {0.0f, 0.0f, 0.0f, 0.5f},        /* rad/s */
        {0.0f, 0.0f, 0.0f, 0.0f}         /* Nm */
    },
    .upright_rad = 0.0f,
    .roll_reference_limit_rad = 0.0523598776f /* 3 deg; not a recovery boundary */
};
static app_control_tuning_t current_tuning;
static bool initialized;
static volatile bool storage_active;
static volatile bool balance_requested;
/* Set after each motor's enable command is submitted; cleared after that
 * motor's disable command is submitted. Actual FOC state comes from feedback. */
static bool reaction_wheel_enable_requested;
static bool rear_wheel_enable_requested;

static bool host_command_is_fresh(uint32_t now_ms)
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

/* Optional rear shutdown retries independently of the balance controller. */
static void disable_rear_outputs(void)
{
    if (rear_wheel_enable_requested &&
        driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, false)) {
        rear_wheel_enable_requested = false;
    }
    (void)driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL, 0.0f);
    (void)driver_servo_set_angle(0.0f);
}

/* Return status covers only balance commands submitted locally, not FOC
 * acknowledgement. Rear shutdown errors cannot block a balance start. */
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
    /* Rear-wheel and steering shutdown is best effort.  Their availability
     * must never prevent the independent balance controller from stopping or
     * starting. */
    bool torque_ok = driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL, 0.0f);
    app_control_torque_nm = 0.0f;
    disable_rear_outputs();

    return torque_ok && disable_ok;
}

static void service_rear_outputs(uint32_t now_ms)
{
    bool rear_run = host_command_is_fresh(now_ms) && driver_comm_command.run;

    /* The rear wheel is a separately optional actuator.  Its command path is
     * best effort: a stale host command or rear FOC problem must not stop the
     * reaction-wheel balance loop. */
    if (!rear_run || motor_has_fault(DRIVER_MOTOR_REAR_WHEEL)) {
        disable_rear_outputs();
        return;
    }

    if (!rear_wheel_enable_requested &&
        driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, true)) {
        rear_wheel_enable_requested = true;
    }
    (void)driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL,
                                 driver_comm_command.rear_motor_speed_rpm);
    (void)driver_servo_set_angle(driver_comm_command.steering_rad);
}

static void enter_fault(uint32_t fault)
{
    app_control_fault_flags |= fault;
    app_control_mode = APP_CONTROL_FAULT;
    app_balance_reset();
    (void)disable_outputs(); /* FAULT retries on subsequent control ticks. */
}

static bool enable_outputs(void)
{
    /* Submit only the reaction-wheel enable command. Rear-wheel enable is
     * owned by service_rear_outputs() and is optional for balance. */
    if (!reaction_wheel_enable_requested &&
        driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, true)) {
        reaction_wheel_enable_requested = true;
    }

    return reaction_wheel_enable_requested;
}

void app_control_init(void)
{
    app_control_mode = APP_CONTROL_STOP;
    app_control_fault_flags = APP_CONTROL_FAULT_NONE;
    current_tuning = default_tuning;
    app_control_torque_nm = 0.0f;
    reaction_wheel_enable_requested = false;
    rear_wheel_enable_requested = false;
    initialized = true;
    storage_active = false;
    balance_requested = false;
    app_balance_init();
}

void app_control_request_balance(bool enable)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (!enable || (initialized && !storage_active &&
                    app_control_mode != APP_CONTROL_FAULT)) {
        balance_requested = enable;
    }
    __set_PRIMASK(irq_state);
}

bool app_control_balance_requested(void)
{
    return balance_requested;
}

bool app_control_clear_fault(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (!initialized || app_control_mode != APP_CONTROL_FAULT ||
        balance_requested) {
        __set_PRIMASK(irq_state);
        return false;
    }
    app_control_fault_flags = APP_CONTROL_FAULT_NONE;
    app_control_mode = APP_CONTROL_STOP;
    app_balance_reset();
    __set_PRIMASK(irq_state);
    return true;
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

const app_control_tuning_t *app_control_current_tuning(void)
{
    return &current_tuning;
}

void app_control_get_tuning(app_control_tuning_t *tuning)
{
    if (tuning == NULL) {
        return;
    }
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    *tuning = current_tuning;
    __set_PRIMASK(irq_state);
}

bool app_control_tuning_valid(const app_control_tuning_t *tuning)
{
    if (tuning == NULL || !isfinite(tuning->upright_rad) ||
        !isfinite(tuning->roll_reference_limit_rad) ||
        tuning->roll_reference_limit_rad < 0.0f) {
        return false;
    }
    for (unsigned int i = 0; i < 3U; ++i) {
        const app_control_pid_params_t *p = &tuning->loop[i];
        if (!isfinite(p->kp) || p->kp < 0.0f ||
            !isfinite(p->ki) || p->ki < 0.0f ||
            !isfinite(p->kd) || p->kd < 0.0f ||
            !isfinite(p->output_limit) || p->output_limit < 0.0f) {
            return false;
        }
    }

    return true;
}

bool app_control_storage_begin(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (!initialized || storage_active || app_control_mode != APP_CONTROL_STOP ||
        balance_requested) {
        __set_PRIMASK(irq_state);
        return false;
    }
    storage_active = true;
    __set_PRIMASK(irq_state);
    if (!disable_outputs()) {
        storage_active = false;
        return false;
    }
    return true;
}

void app_control_storage_end(void)
{
    storage_active = false;
}

bool app_control_apply_tuning(const app_control_tuning_t *tuning)
{
    if (!app_control_tuning_valid(tuning)) {
        return false;
    }
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    /* Check again inside the commit: STOP observed by UI may already have
     * changed, or the next control tick may be about to accept a balance
     * request. */
    if (!initialized || app_control_mode != APP_CONTROL_STOP ||
        (!storage_active && balance_requested)) {
        __set_PRIMASK(irq_state);
        return false;
    }
    current_tuning = *tuning;
    app_balance_reset();
    __set_PRIMASK(irq_state);
    return true;
}

void app_control_tick(void)
{
    uint32_t now_ms;
    app_balance_input_t balance_input;
    if (!initialized || storage_active) {
        return;
    }

    now_ms = HAL_GetTick();

    switch (app_control_mode) {
    case APP_CONTROL_STOP:
        app_balance_reset();
        if (!disable_outputs()) {
            break; /* Retry next tick before accepting another start. */
        }
        if (balance_requested) {
            app_control_mode = APP_CONTROL_ARMING;
        }
        break;

    case APP_CONTROL_ARMING:
        if (!balance_requested) {
            (void)disable_outputs(); /* STOP retries if submission fails. */
            app_control_mode = APP_CONTROL_STOP;
            break;
        }
        if (!imu_is_fresh(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_IMU_TIMEOUT);
            break;
        }
        if (!reaction_wheel_enable_requested &&
            !enable_outputs()) {
            enter_fault(APP_CONTROL_FAULT_CONTROL);
            break;
        }
        if (motor_has_fault(DRIVER_MOTOR_REACTION_WHEEL)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_ERROR);
            break;
        }
        /* The real driver publishes enabled=true after FOC acknowledgement.
         * Upright-angle checking is added after the IMU calibration is known. */
        if (reaction_wheel_is_ready(now_ms)) {
            app_control_mode = APP_CONTROL_BALANCE;
            app_balance_reset();
        }
        /* Continue pending rear shutdown even while waiting for the flywheel.
         * Rear failures do not gate this transition. */
        disable_rear_outputs();
        break;

    case APP_CONTROL_BALANCE:
        if (!balance_requested) {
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
        if (!reaction_wheel_is_ready(now_ms)) {
            enter_fault(APP_CONTROL_FAULT_MOTOR_TIMEOUT);
            break;
        }
        balance_input.roll_rad = driver_imu_data.roll_rad;
        balance_input.roll_rate_rad_s = driver_imu_data.roll_rate_rad_s;
        balance_input.reaction_wheel_speed_rad_s =
            driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm *
            RAD_S_PER_RPM;
        app_control_torque_nm = app_balance_update(&balance_input,
                                                   current_tuning.upright_rad,
                                                   CONTROL_PERIOD_MS);
        if (!isfinite(app_control_torque_nm)) {
            enter_fault(APP_CONTROL_FAULT_CONTROL);
            break;
        }
        if (!driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL,
                                     app_control_torque_nm)) {
            enter_fault(APP_CONTROL_FAULT_CONTROL);
            break;
        }
        service_rear_outputs(now_ms);
        break;

    case APP_CONTROL_FAULT:
    default:
        (void)disable_outputs();
        break;
    }

}
