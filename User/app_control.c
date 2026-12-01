#include "app_control.h"
#include "app_observer.h"
#include "app_moving_bias.h"
#include "app_balance.h"
#include "app_capture.h"
#include "app_identify.h"
#include "app_fault.h"
#include "app_debug.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_servo.h"
#include "main.h"
#include <math.h>

volatile app_control_mode_t app_control_mode;
volatile float app_control_torque_nm;
static bool initialized;
static app_control_margin_t saturation;
app_control_margin_t app_control_margins(void) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    app_control_margin_t m=saturation;
    float rpm=driver_motor_feedback[0].speed_rpm;
    const app_balance_tuning_t *c=app_balance_current_tuning();
    m.speed_valid=app_fault_motor_feedback_fresh(HAL_GetTick()) && isfinite(rpm);
    m.speed_positive=m.speed_valid ? c->wheel_limit_rpm-rpm : NAN;
    m.speed_negative=m.speed_valid ? c->wheel_limit_rpm+rpm : NAN;
    m.command_positive=c->loop[2].output_limit-app_control_torque_nm;
    m.command_negative=c->loop[2].output_limit+app_control_torque_nm;
    __set_PRIMASK(mask); return m;
}

static volatile bool parameter_update_active;
static volatile bool steering_center_hold;
static volatile uint32_t steering_hold_started_ms;
#define STEERING_CENTER_HOLD_MS 20U /* TIM2现有50Hz PWM的一个完整周期。 */
static volatile bool balance_requested;
static volatile bool preparation_requested;
static uint32_t arming_started_ms;
/* INIT/enable was accepted: submit a stop when leaving the active operation.
 * Clear after stop submission; the driver owns the physical stop handshake. */
static bool reaction_stop_required;
static bool rear_enable_submitted;
typedef enum { REAR_INIT, REAR_CLEAR, REAR_ARM, REAR_PULSE, REAR_SPEED } rear_operation_t;
static rear_operation_t rear_operation;
static uint32_t rear_started_ms, rear_duration_ms, ground_drive_ms;
enum { GROUND_BRAKE_TIMEOUT_MS = 5000, GROUND_SETTLED_MS = 200,
       MARK_GROUND_DRIVE = 60001, MARK_GROUND_BRAKE = 60002,
       MARK_GROUND_SETTLED = 60003, MARK_GROUND_TIMEOUT = 60004,
       MARK_GROUND_DISTANCE_BRAKE = 60005, MARK_GROUND_FEEDBACK_GAP = 60006 };
static float ground_goal_turns, ground_travel_turns, ground_last_rpm, ground_smooth_rpm;
static uint32_t ground_position_ms;
static uint32_t ground_last_feedback_ms, ground_quiet_start_ms;
static bool ground_quiet;
/* Held until a fresh output-off confirmation, including after operator STOP. */
static bool rear_stop_pending;
static bool rear_speed_active, rear_speed_ready, rear_serial_speed, rear_host_inhibit;
static uint32_t rear_speed_started_ms;
static float rear_target_rpm, rear_user_rpm;
static void stop_rear_outputs(void)
{
    if (rear_enable_submitted) rear_stop_pending = true;
    if (rear_enable_submitted &&
        driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, false)) {
        rear_enable_submitted = false;
    }
    (void)driver_motor_set_torque(DRIVER_MOTOR_REAR_WHEEL, 0.0f);
    rear_speed_active = rear_speed_ready = rear_serial_speed = false;
    rear_target_rpm = 0.0f;
    ground_drive_ms = 0U;
}

/* Called repeatedly while stopped/faulted so failed submissions are retried.
 * True means the driver accepted the requests, not that the FOC is stopped.
 * Rear shutdown is independent. */
static bool request_balance_stop(void)
{
    bool disable_accepted = true;
    if (reaction_stop_required) {
        disable_accepted = driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, false);
        if (disable_accepted) reaction_stop_required = false;
    }
    bool zero_accepted = driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL, 0.0f);
    app_control_torque_nm = 0.0f;
    return disable_accepted && zero_accepted;
}

static bool enable_reaction_wheel(void)
{
    if (!reaction_stop_required) {
        reaction_stop_required =
            driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, true);
    }
    return reaction_stop_required;
}

static bool rear_feedback_ready(uint32_t now)
{
    driver_motor_feedback_t f = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
    return f.valid && !f.fault && isfinite(f.speed_rpm) &&
        (uint32_t)(now-f.timestamp_ms) <= MOTOR_REAR_FEEDBACK_TIMEOUT_MS &&
        fabsf(f.speed_rpm) < MOTOR_REAR_TRIP_RPM;
}

static bool rear_start_speed(float rpm, uint32_t now)
{
    if (rear_stop_pending || !rear_feedback_ready(now) ||
        !driver_motor_prepared_for(DRIVER_MOTOR_REAR_WHEEL) ||
        !driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL, rpm)) return false;
    rear_enable_submitted = rear_stop_pending = rear_speed_active = true;
    rear_speed_ready = false;
    rear_speed_started_ms = now;
    rear_target_rpm = rpm;
    return true;
}

static void rear_speed_tick(uint32_t now)
{
    if (!rear_feedback_ready(now)) { app_control_rear_stop(); return; }
    /* The driver owns the 50 Hz stream; FOC owns the 2 kHz speed loop. */
    if (!driver_motor_set_speed(DRIVER_MOTOR_REAR_WHEEL, rear_target_rpm)) {
        app_control_rear_stop(); return;
    }
    if (!driver_motor_feedback[1].enabled) {
        if (rear_speed_ready || (uint32_t)(now-rear_speed_started_ms) >= ARMING_TIMEOUT_MS)
            app_control_rear_stop();
        return;
    }
    rear_speed_ready = true;
}

/* Count elapsed time between distinct CAN feedback samples. A noisy sample
 * or a gap longer than two control frames starts a new quiet interval. */
static bool ground_speed_settled(void)
{
    driver_motor_feedback_t f = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
    uint32_t gap = f.timestamp_ms - ground_last_feedback_ms;
    if (!gap) return false;
    ground_last_feedback_ms = f.timestamp_ms;
    if (!f.valid || !f.enabled || f.fault || !isfinite(f.speed_rpm) || fabsf(f.speed_rpm) > 2.0f) {
        ground_quiet = false;
        return false;
    }
    if (!ground_quiet || gap > 2U * MOTOR_REAR_CONTROL_MS) {
        ground_quiet = true;
        ground_quiet_start_ms = f.timestamp_ms;
    }
    return (uint32_t)(f.timestamp_ms - ground_quiet_start_ms) >= GROUND_SETTLED_MS;
}

/* Net shaft travel in the commanded direction. PI4 ground stops measured
 * from the main zero-speed request, including CAN and actuator delay. */
static float braking_turns(float rpm)
{
    static const float speed[] = {0, 43.9f, 87.0f, 125.2f, 137.8f, 153.4f};
    static const float travel[] = {0, .811f, 1.634f, 2.809f, 3.219f, 3.543f};
    unsigned i = 1;
    while (i + 1 < sizeof(speed)/sizeof(speed[0]) && rpm > speed[i]) ++i;
    return travel[i-1] + (travel[i] - travel[i-1]) *
           (rpm - speed[i-1]) / (speed[i] - speed[i-1]);
}

static unsigned ground_brake_reason(uint32_t now)
{
    driver_motor_feedback_t f = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
    if (!rear_feedback_ready(now)) return 0; /* rear_speed_tick owns faults */
    int32_t dt = (int32_t)(f.timestamp_ms - ground_position_ms);
    if (dt <= 0) return 0;
    if ((uint32_t)dt > MOTOR_REAR_FEEDBACK_TIMEOUT_MS) return MARK_GROUND_FEEDBACK_GAP;
    float rpm = rear_target_rpm > 0 ? f.speed_rpm : -f.speed_rpm;
    ground_travel_turns += (ground_last_rpm + rpm) * (float)dt / 120000.0f;
    ground_smooth_rpm += (rpm - ground_smooth_rpm) * (float)dt / (60.0f + dt);
    ground_position_ms = f.timestamp_ms;
    ground_last_rpm = rpm;
    return ground_travel_turns + braking_turns(fmaxf(0, ground_smooth_rpm)) >= ground_goal_turns
        ? MARK_GROUND_DISTANCE_BRAKE : 0;
}

static void update_rear_outputs(uint32_t now_ms, const driver_comm_command_t *command)
{
    if (app_identify_active()) { app_control_rear_stop(); return; }
    if (rear_serial_speed) {
        uint32_t elapsed = now_ms - rear_started_ms;
        if (rear_duration_ms && elapsed >= rear_duration_ms) {
            if (ground_drive_ms) (void)app_capture_mark(MARK_GROUND_TIMEOUT);
            app_control_rear_stop();
            return;
        }
        unsigned brake_reason = 0;
        if (ground_drive_ms && rear_target_rpm != 0.0f) {
            if (elapsed >= ground_drive_ms) brake_reason = MARK_GROUND_BRAKE;
            else if (ground_goal_turns > 0) brake_reason = ground_brake_reason(now_ms);
        }
        if (brake_reason) {
            rear_target_rpm = 0.0f;
            ground_quiet = false;
            ground_last_feedback_ms = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].timestamp_ms;
            if (elapsed + GROUND_BRAKE_TIMEOUT_MS < rear_duration_ms)
                rear_duration_ms = elapsed + GROUND_BRAKE_TIMEOUT_MS;
            (void)app_capture_mark(brake_reason);
        }
        rear_speed_tick(now_ms);
        if (ground_drive_ms && rear_target_rpm == 0.0f && ground_speed_settled()) {
            (void)app_capture_mark(MARK_GROUND_SETTLED);
            app_control_rear_stop();
        }
        return;
    }
    /* A fresh zero or an expired command releases the manual-stop interlock.
     * Invalid speed values cannot release it. TIM7 uses its own SPI snapshot. */
    if (!command->valid || (command->speed_valid && !command->run))
        rear_host_inhibit = false;
    if (rear_host_inhibit) { stop_rear_outputs(); return; }
    float rpm = command->valid && command->speed_valid ?
        command->rear_motor_speed_rpm : 0.0f;
    if (!isfinite(rpm) || fabsf(rpm) >= MOTOR_REAR_SPEED_LIMIT_RPM) {
        app_control_rear_stop(); return;
    }
    if (!rear_speed_active) {
        /* Zero/timeout never arms a stopped motor. An active host session
         * remains enabled at zero after 200 ms without a valid command. */
        if (!command->run || !command->speed_valid) return;
        if (!rear_start_speed(rpm, now_ms)) {
            rear_host_inhibit = true; return;
        }
    }
    rear_target_rpm = rpm;
    rear_speed_tick(now_ms);
}

/* One-time transition work. Output retries belong to the periodic paths. */
static void change_mode(app_control_mode_t mode)
{
    if (app_control_mode != mode) {
        app_identify_abort(IDENT_MODE);
        app_debug_mode_changed((uint32_t)app_control_mode, (uint32_t)mode);
        app_control_mode = mode;
        saturation.base_continuous_ms=saturation.final_continuous_ms=0;
        if(mode==APP_CONTROL_BALANCE) {
            saturation=(app_control_margin_t){0};
        }
        app_balance_reset();
        app_moving_bias_reset();
    }
}

static bool host_overspeed_fault(void)
{
    if (app_fault_flags == APP_FAULT_OVERSPEED) return true;
    if (app_fault_flags != APP_FAULT_MOTOR_ERROR) return false;
    driver_motor_diag_t diag;
    driver_motor_get_diag(&diag);
    return diag.first_stop.valid && diag.first_stop.reason == MOTOR_STOP_OVERSPEED;
}

static void enter_fault(uint32_t fault)
{
    app_debug_fault(fault);
    app_fault_raise(fault);
    change_mode(APP_CONTROL_FAULT);
    reaction_stop_required = true; /* Preserve the original handling of other faults. */
    if (host_overspeed_fault()) {
        balance_requested = preparation_requested = false;
        reaction_stop_required = !app_control_brake_after_overspeed();
    }
    (void)request_balance_stop();
    stop_rear_outputs();
    (void)driver_servo_set_pulse_us(DRIVER_SERVO_CENTER_PULSE_US);
}

void app_control_init(void)
{
    app_control_mode = APP_CONTROL_STOP;
    app_control_torque_nm = 0.0f;
    reaction_stop_required = false;
    rear_enable_submitted = false;
    parameter_update_active = false;
    steering_center_hold = false;
    steering_hold_started_ms = 0U;
    balance_requested = false;
    preparation_requested = false;
    app_fault_clear();
    app_balance_init();
    app_moving_bias_reset();
    saturation=(app_control_margin_t){0};
    app_identify_init();
    initialized = true;
    rear_stop_pending = false;
    rear_speed_active = rear_speed_ready = rear_serial_speed = rear_host_inhibit = false;
    rear_target_rpm = 0.0f;
    rear_user_rpm = MOTOR_REAR_DEFAULT_TARGET_RPM;
    rear_started_ms = rear_duration_ms = ground_drive_ms = 0U;
}

/* Shared admission for preparation/start. Caller holds the short lock. */
static app_control_request_result_t start_request_status(bool require_prepared)
{
    if (!initialized) return APP_REQUEST_NOT_INITIALIZED;
    if (parameter_update_active) return APP_REQUEST_PARAMETER_UPDATE;
    if (balance_requested) return APP_REQUEST_RUN_ACTIVE;
    if (app_control_mode != APP_CONTROL_STOP) return APP_REQUEST_WRONG_MODE;
    if (rear_stop_pending) return APP_REQUEST_MOTOR_BUSY;
    /* Configured CAN IDs do not prove a rear FOC is connected. A never-seen,
     * unused rear node must not block flywheel-only operation. Once observed,
     * keep requiring fresh output-off confirmation even if it disconnects.
     * Locally requested rear operations are also covered by stop_pending. */
    if (driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].valid &&
        !driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL)) return APP_REQUEST_MOTOR_BUSY;
    if (driver_motor_busy()) return APP_REQUEST_MOTOR_BUSY;
    if (!driver_motor_stopped()) return APP_REQUEST_NOT_STOPPED;
    if (require_prepared && !driver_motor_prepared()) return APP_REQUEST_NOT_PREPARED;
    if (require_prepared && app_balance_current_tuning()->lqr.mode!=2 &&
        app_balance_dynamic_mode() && app_balance_dynamic_blocker())
        return APP_REQUEST_DYNAMIC_CONFIG;
    return APP_REQUEST_OK;
}

app_control_request_result_t app_control_request_balance(bool enable)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_control_request_result_t result = enable ? start_request_status(true) : APP_REQUEST_OK;
    if (result == APP_REQUEST_OK) {
        if (!enable) app_identify_abort(IDENT_MODE);
        balance_requested = enable;
        if (!enable) preparation_requested = false;
        if (!enable && initialized && app_control_mode != APP_CONTROL_FAULT) {
            /* Driver retains the current session only for speed-based braking.
             * STOP ticks may clear balance torque without cancelling the brake. */
            reaction_stop_required = !driver_motor_brake();
        }
        if (!enable && (rear_enable_submitted || app_control_mode == APP_CONTROL_REAR_TEST))
            app_control_rear_stop();
    }
    __set_PRIMASK(mask);
    return result;
}

app_control_request_result_t app_control_request_prepare(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_control_request_result_t result = start_request_status(false);
    if (result == APP_REQUEST_OK) {
        if (!driver_motor_prepare()) result = APP_REQUEST_DRIVER_REJECTED;
        else {
            preparation_requested = true;
            reaction_stop_required = true;
            change_mode(APP_CONTROL_PREPARING);
        }
    }
    __set_PRIMASK(mask);
    return result;
}

bool app_control_balance_requested(void) { return balance_requested; }

static const char *rear_admission(void)
{
    if (!initialized) return "NOT_INITIALIZED";
    if (parameter_update_active) return "PARAMETER_UPDATE";
    if (app_control_mode != APP_CONTROL_STOP || balance_requested || preparation_requested)
        return "NEED_STOP";
    if (rear_stop_pending) return "REAR_STOP_PENDING";
    /* Rear-only bench operation does not require an IMU or a connected flywheel.
     * It must not interrupt an outstanding flywheel preparation/start/stop. */
    if (reaction_stop_required || driver_motor_feedback[0].enabled) return "FLYWHEEL_ACTIVE";
    if (app_fault_flags) return "APP_FAULT";
    return NULL;
}

/* SPI rear-only operation uses the same prepared/stopped admission as the
 * console. A5 frames cannot perform INIT or start flywheel balance. */
static void start_rear_host_from_stop(uint32_t now, const driver_comm_command_t *command)
{
    if (!command->valid || (command->speed_valid && !command->run))
        rear_host_inhibit = false;
    if (rear_host_inhibit || !command->valid || !command->speed_valid || !command->run ||
        rear_admission() != NULL) return;
    if (!rear_start_speed(command->rear_motor_speed_rpm, now)) {
        rear_host_inhibit = true; return;
    }
    rear_operation = REAR_SPEED;
    rear_serial_speed = false;
    rear_started_ms = now; rear_duration_ms = 0U;
    change_mode(APP_CONTROL_REAR_TEST);
}

static void rear_begin(rear_operation_t operation)
{
    rear_operation = operation; rear_started_ms = HAL_GetTick();
    rear_duration_ms = MOTOR_REAR_TEST_MAX_MS;
    rear_enable_submitted = true; rear_stop_pending = true;
    change_mode(APP_CONTROL_REAR_TEST);
}

const char *app_control_rear_prepare(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    const char *error = rear_admission();
    if (!error && !driver_motor_prepare_for(DRIVER_MOTOR_REAR_WHEEL)) error = "REAR_NOT_STOPPED_OR_FAULT";
    if (!error) rear_begin(REAR_INIT);
    __set_PRIMASK(mask); return error;
}

const char *app_control_rear_arm(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    const char *error = rear_admission();
    if (!error && !driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL, true)) error = "REAR_NOT_PREPARED_OR_MOVING";
    if (!error) rear_begin(REAR_ARM);
    __set_PRIMASK(mask); return error;
}

const char *app_control_rear_torque(float torque_nm, uint32_t duration_ms)
{
    if (!isfinite(torque_nm) || fabsf(torque_nm) > MOTOR_REAR_TORQUE_LIMIT_NM ||
        duration_ms == 0U || duration_ms > MOTOR_REAR_TEST_MAX_MS) return "REAR_RANGE";
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    const char *error = NULL;
    driver_motor_feedback_t f = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
    uint32_t now = HAL_GetTick();
    if (!initialized || parameter_update_active || app_control_mode != APP_CONTROL_REAR_TEST ||
        (rear_operation != REAR_ARM && rear_operation != REAR_PULSE) ||
        (uint32_t)(now - rear_started_ms) >= rear_duration_ms ||
        !f.valid || !f.enabled || f.fault || (uint32_t)(now - f.timestamp_ms) > MOTOR_REAR_FEEDBACK_TIMEOUT_MS)
        error = "REAR_NOT_RUNNING";
    else if (!driver_motor_set_torque(DRIVER_MOTOR_REAR_WHEEL, torque_nm)) error = "DRIVER_REJECTED";
    else { rear_operation = REAR_PULSE; rear_started_ms = now; rear_duration_ms = duration_ms; }
    __set_PRIMASK(mask); return error;
}

static const char *rear_speed_request(float rpm, uint32_t duration_ms, uint32_t drive_ms, float turns)
{
    if (!isfinite(rpm) || fabsf(rpm) >= MOTOR_REAR_SPEED_LIMIT_RPM ||
        duration_ms > MOTOR_REAR_TEST_MAX_MS) return "REAR_RANGE";
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    uint32_t now = HAL_GetTick();
    const char *error = NULL;
    if (!initialized || parameter_update_active || app_fault_flags || app_identify_active() || ground_drive_ms)
        error = "REAR_BUSY";
    else if (drive_ms && (app_control_mode != APP_CONTROL_BALANCE || !balance_requested))
        error = "NEED_BALANCE";
    else if (drive_ms && rear_speed_active) error = "REAR_BUSY";
    else if (app_control_mode != APP_CONTROL_STOP && app_control_mode != APP_CONTROL_REAR_TEST &&
             app_control_mode != APP_CONTROL_BALANCE) error = "NEED_STOP_OR_BALANCE";
    else if (app_control_mode == APP_CONTROL_STOP) error = rear_admission();
    else if (app_control_mode == APP_CONTROL_BALANCE && !balance_requested) error = "NEED_STOP_OR_BALANCE";
    else if (app_control_mode == APP_CONTROL_REAR_TEST &&
             rear_operation != REAR_ARM && rear_operation != REAR_PULSE && rear_operation != REAR_SPEED)
        error = "REAR_BUSY";
    if (!error && !rear_feedback_ready(now)) error = "REAR_FEEDBACK";
    if (!error && !rear_speed_active) {
        if (app_control_mode == APP_CONTROL_REAR_TEST) error = "REAR_STOP_BEFORE_MODE_CHANGE";
        else if (!rear_start_speed(rpm, now)) error = "REAR_NOT_PREPARED_OR_STOPPED";
    }
    if (!error) {
        rear_target_rpm = rpm;
        ground_drive_ms = drive_ms;
        ground_goal_turns = turns;
        if (turns > 0) {
            ground_position_ms = now;
            ground_last_rpm = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].speed_rpm * (rpm > 0 ? 1 : -1);
            ground_smooth_rpm = ground_last_rpm;
            ground_travel_turns = 0;
        }
        if (drive_ms) (void)app_capture_mark(MARK_GROUND_DRIVE);
        else rear_user_rpm = rpm;
        rear_serial_speed = true; rear_host_inhibit = true;
        rear_started_ms = now; rear_duration_ms = duration_ms; rear_operation = REAR_SPEED;
        if (app_control_mode == APP_CONTROL_STOP) change_mode(APP_CONTROL_REAR_TEST);
    }
    __set_PRIMASK(mask); return error;
}

const char *app_control_rear_speed(float rpm, uint32_t duration_ms)
{
    return rear_speed_request(rpm, duration_ms, 0U, 0.0f);
}

const char *app_control_rear_ground(float rpm, uint32_t drive_ms)
{
    return app_control_rear_ground_distance(rpm, drive_ms, 0.0f);
}

const char *app_control_rear_ground_distance(float rpm, uint32_t drive_ms, float turns)
{
    if (!isfinite(turns) || turns < 0 || fabsf(rpm) < 0.1f || !drive_ms || drive_ms >= MOTOR_REAR_TEST_MAX_MS)
        return "REAR_RANGE";
    uint32_t total_ms = drive_ms + GROUND_BRAKE_TIMEOUT_MS;
    if (total_ms > MOTOR_REAR_TEST_MAX_MS) total_ms = MOTOR_REAR_TEST_MAX_MS;
    return rear_speed_request(rpm, total_ms, drive_ms, turns);
}

const char *app_control_rear_set_target(float rpm)
{
    if (!isfinite(rpm) || fabsf(rpm) >= MOTOR_REAR_SPEED_LIMIT_RPM) return "REAR_RANGE";
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    const char *error = !initialized ? "NOT_INITIALIZED" :
                        ground_drive_ms ? "REAR_BUSY" : parameter_update_active ? "PARAMETER_UPDATE" : NULL;
    if (!error) {
        rear_user_rpm = rpm;
        if (rear_speed_active && rear_serial_speed) rear_target_rpm = rpm;
    }
    __set_PRIMASK(mask); return error;
}

app_control_rear_status_t app_control_rear_status(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    app_control_rear_status_t s = {
        .speed_active = rear_speed_active, .ready = rear_speed_ready,
        .serial = rear_serial_speed, .host_inhibited = rear_host_inhibit,
        .target_rpm = rear_target_rpm, .setpoint_rpm = rear_user_rpm,
        .ground_braking = ground_drive_ms && rear_target_rpm == 0.0f,
        .continuous = rear_speed_active && rear_serial_speed && rear_duration_ms == 0U
    };
    __set_PRIMASK(mask); return s;
}

const char *app_control_rear_clear(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    /* CLEAR can recover a stop that never confirmed; it cannot interrupt a test. */
    const char *error = NULL;
    if (!initialized || parameter_update_active || app_control_mode != APP_CONTROL_STOP || balance_requested)
        error = "NEED_STOP";
    else if (!driver_motor_clear_fault_for(DRIVER_MOTOR_REAR_WHEEL)) error = "DRIVER_REJECTED";
    else rear_begin(REAR_CLEAR);
    __set_PRIMASK(mask); return error;
}

void app_control_rear_stop(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    rear_host_inhibit = true;
    rear_enable_submitted = true; rear_stop_pending = true;
    (void)driver_motor_set_torque(DRIVER_MOTOR_REAR_WHEEL, 0.0f);
    stop_rear_outputs();
    if (app_control_mode == APP_CONTROL_REAR_TEST) change_mode(APP_CONTROL_STOP);
    __set_PRIMASK(mask);
}

static void rear_tick(uint32_t now, const driver_comm_command_t *command)
{
    if (rear_operation == REAR_SPEED) { update_rear_outputs(now, command); return; }
    if (driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].fault && rear_operation != REAR_CLEAR) {
        app_control_rear_stop(); return;
    }
    if (rear_operation == REAR_INIT || rear_operation == REAR_CLEAR) {
        if (!driver_motor_busy_for(DRIVER_MOTOR_REAR_WHEEL)) {
            app_control_rear_stop();
        }
    } else if ((uint32_t)(now - rear_started_ms) >= rear_duration_ms ||
               !driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].valid ||
               (uint32_t)(now - driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].timestamp_ms) > MOTOR_REAR_FEEDBACK_TIMEOUT_MS) {
        app_control_rear_stop();
    }
}

bool app_control_brake_after_overspeed(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    bool accepted = initialized && !parameter_update_active && !balance_requested &&
        app_control_mode == APP_CONTROL_FAULT && host_overspeed_fault() &&
        driver_motor_brake_after_overspeed();
    if (accepted) reaction_stop_required = false;
    __set_PRIMASK(mask);
    return accepted;
}

app_control_request_result_t app_control_clear_fault(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_control_request_result_t result;
    if (!initialized) result = APP_REQUEST_NOT_INITIALIZED;
    else if (parameter_update_active) result = APP_REQUEST_PARAMETER_UPDATE;
    else if (balance_requested) result = APP_REQUEST_RUN_ACTIVE;
    else if (app_control_mode != APP_CONTROL_STOP && app_control_mode != APP_CONTROL_FAULT)
        result = APP_REQUEST_WRONG_MODE;
    else if (!driver_motor_clear_fault()) result = APP_REQUEST_DRIVER_REJECTED;
    else {
        app_fault_clear();
        change_mode(APP_CONTROL_STOP);
        result = APP_REQUEST_OK;
    }
    __set_PRIMASK(mask);
    return result;
}

void app_control_check_start(app_control_start_check_t *check)
{
    if (check == NULL) return;
    /* Copy only the inputs needed for readiness; no CAN registers, UART stats,
     * log buffers or full diagnostic reports in this critical section. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    app_control_mode_t mode = app_control_mode;
    bool requested = balance_requested, prepared = driver_motor_prepared();
    bool stopped = driver_motor_stopped();
    uint32_t faults = app_fault_flags;
    driver_imu_data_t imu = driver_imu_data;
    driver_motor_feedback_t motor = driver_motor_feedback[0];
    float upright = app_balance_current_tuning()->upright_rad;
    check->request_result = start_request_status(true);
    __set_PRIMASK(mask);

    uint32_t blocks = 0U;
    if (mode != APP_CONTROL_STOP) blocks |= APP_START_MODE;
    if (requested) blocks |= APP_START_REQUEST;
    if (!prepared) blocks |= APP_START_PREPARED;
    if (!stopped) blocks |= APP_START_OUTPUT;
    if (!imu.valid || (uint32_t)(now - imu.timestamp_ms) > IMU_TIMEOUT_MS ||
        !isfinite(imu.roll_rad) || !isfinite(imu.roll_rate_rad_s)) blocks |= APP_START_IMU;
    /* The driver publishes NAN when its protocol speed-valid bit is absent. */
    if (!motor.valid || (uint32_t)(now - motor.timestamp_ms) > MOTOR_TIMEOUT_MS ||
        !isfinite(motor.speed_rpm)) blocks |= APP_START_FEEDBACK;
    if (motor.fault) blocks |= APP_START_MOTOR_FAULT;
    check->roll_error_rad = imu.roll_rad - upright;
    check->wheel_rpm = motor.speed_rpm;
    if (!isfinite(check->roll_error_rad) || fabsf(check->roll_error_rad) >= BALANCE_ARM_ROLL_RAD)
        blocks |= APP_START_ANGLE;
    if (!isfinite(motor.speed_rpm) || fabsf(motor.speed_rpm) >= fminf(WHEEL_ARM_SPEED_RPM,app_balance_current_tuning()->wheel_limit_rpm)) blocks |= APP_START_SPEED;
    if (faults) blocks |= APP_START_FAULT;
    check->blockers = blocks;
}

bool app_control_begin_parameter_update(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_capture_state_t capture_state=app_capture_status().state;
    if (!initialized || parameter_update_active || rear_stop_pending || app_fault_flags || app_identify_active() ||
        capture_state==APP_CAPTURE_RUNNING || capture_state==APP_CAPTURE_STREAMING || capture_state==APP_CAPTURE_DRAINING ||
        app_control_mode != APP_CONTROL_STOP || balance_requested || preparation_requested ||
        !driver_motor_stopped()) {
        __set_PRIMASK(mask);
        return false;
    }
    parameter_update_active = true;
    bool center_request_accepted = driver_servo_set_pulse_us(DRIVER_SERVO_CENTER_PULSE_US);
    __set_PRIMASK(mask);
    bool stop_request_accepted = request_balance_stop();
    stop_rear_outputs();
    if (!stop_request_accepted || !center_request_accepted) app_control_end_parameter_update();
    return stop_request_accepted && center_request_accepted;
}

void app_control_end_parameter_update(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (parameter_update_active) {
        /* CCR是预装请求：结束后再保持一周期，不能被旧转向立即覆盖。
         * 不等待、不向运行中的TIM2发UG，不代表机械回中已完成。 */
        steering_hold_started_ms = HAL_GetTick();
        steering_center_hold = true;
        parameter_update_active = false;
    }
    __set_PRIMASK(mask);
}

void app_control_publish_status(void)
{
    if (!initialized) return;
    /* Capture and publish one consistent snapshot across control/IMU IRQs.
     * Only fixed-size field copies belong in this short critical section. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    driver_comm_status.run = app_control_mode == APP_CONTROL_BALANCE;
    driver_comm_status.roll_rad = driver_imu_data.roll_rad;
    driver_comm_status.reaction_wheel_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm;
    driver_comm_status.rear_motor_speed_rpm =
        driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].speed_rpm;
    driver_comm_status.reaction_wheel_torque_nm = app_control_torque_nm;
    driver_comm_status.fault_flags = app_fault_flags;
    driver_comm_status.mode = (uint8_t)app_control_mode;
    __set_PRIMASK(mask);
}

void app_control_tick(void)
{
    /* The owner controls freshness even when recording is off. Preserve the
     * preceding result for the moving-reference guard before publishing this
     * tick's validity; the recorder must never clear controller state. */
#if APP_MOVING_REFERENCE_ENABLE
    bool previous_balance_valid = app_balance_debug.valid;
#endif
    app_balance_debug.valid = false;
    if (!initialized) return;
    uint32_t now_ms = HAL_GetTick();
    if (rear_stop_pending && !rear_enable_submitted &&
        driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL)) rear_stop_pending = false;

    /* TIM7独立转向：不依赖主循环发布或平衡run，后轮停机路径不得覆盖。 */
    driver_comm_command_t command;
    driver_comm_get_command(now_ms, &command);
    if (steering_center_hold && !parameter_update_active &&
        (uint32_t)(now_ms - steering_hold_started_ms) >= STEERING_CENTER_HOLD_MS) {
        steering_center_hold = false;
    }
    bool steering_allowed = !parameter_update_active && !steering_center_hold &&
        app_fault_flags == APP_FAULT_NONE &&
        (app_control_mode == APP_CONTROL_STOP || app_control_mode == APP_CONTROL_PREPARING ||
         app_control_mode == APP_CONTROL_ARMING || app_control_mode == APP_CONTROL_BALANCE ||
         (app_control_mode == APP_CONTROL_REAR_TEST && rear_operation == REAR_SPEED));
    uint16_t pulse_us = steering_allowed && command.steering_valid ?
        command.pwm_us : DRIVER_SERVO_CENTER_PULSE_US;
    if (!driver_servo_set_pulse_us(pulse_us)) {
        enter_fault(APP_FAULT_CONTROL);
        return;
    }
    if (parameter_update_active) return;

    /* Both active states honor stop requests before checking sensor faults. */
    if (!balance_requested && (app_control_mode == APP_CONTROL_ARMING ||
                              app_control_mode == APP_CONTROL_BALANCE)) {
        change_mode(APP_CONTROL_STOP);
    }

    switch (app_control_mode) {
    case APP_CONTROL_REAR_TEST:
        (void)request_balance_stop();
        /* Rear speed sessions retain independent SPI steering. */
        rear_tick(now_ms, &command);
        break;
    case APP_CONTROL_STOP: {
        bool stop_request_accepted = request_balance_stop();
        stop_rear_outputs();
        /* A never-seen flywheel can time out during rear-only bench use.
         * valid means ever observed (it stays set after disconnect). INIT/ARM
         * admission still requires fresh, stopped feedback from the flywheel. */
        if (driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].valid &&
            !driver_motor_busy() &&
            driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].fault) {
            enter_fault(APP_FAULT_MOTOR_ERROR);
        } else if (stop_request_accepted && balance_requested) {
            arming_started_ms = now_ms;
            change_mode(APP_CONTROL_ARMING);
        } else if (stop_request_accepted) {
            start_rear_host_from_stop(now_ms, &command);
        }
        break;
    }
    case APP_CONTROL_PREPARING:
        stop_rear_outputs();
        if (!preparation_requested) {
            (void)request_balance_stop();
            change_mode(APP_CONTROL_STOP);
        } else if (driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].fault) {
            preparation_requested = false;
            enter_fault(APP_FAULT_MOTOR_ERROR);
        } else if (!driver_motor_busy()) {
            preparation_requested = false;
            if (driver_motor_prepared()) {
                reaction_stop_required = false;
                change_mode(APP_CONTROL_STOP);
            } else enter_fault(APP_FAULT_CONTROL);
        }
        break;
    case APP_CONTROL_ARMING: {
        if (app_balance_current_tuning()->lqr.mode!=2 &&
            app_balance_dynamic_mode() && app_balance_dynamic_blocker()) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
        uint32_t fault = app_fault_check(now_ms, false);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        if ((uint32_t)(now_ms - arming_started_ms) >= ARMING_TIMEOUT_MS) {
            enter_fault(APP_FAULT_ARMING_TIMEOUT);
            break;
        }
        /* Never arm against an unknown wheel speed. Keep the command zero
         * until fresh feedback and the FOC enable acknowledgement arrive. */
        if (!driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL, 0.0f)) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
        stop_rear_outputs();
        if (!app_fault_motor_feedback_fresh(now_ms)) break;
        if (!enable_reaction_wheel()) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
        if (app_fault_reaction_wheel_ready(now_ms)) {
            change_mode(APP_CONTROL_BALANCE);
        }
        break;
    }
    case APP_CONTROL_BALANCE: {
        uint32_t fault = app_fault_check(now_ms, true);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        float observer_roll=app_observer_update(&app_balance_current_tuning()->observer,
            driver_imu_data.roll_rad, driver_imu_data.roll_rate_rad_s,
            driver_imu_data.sequence, app_identify_active(),
            (saturation.final_continuous_ms != 0U || saturation.base_continuous_ms != 0U), CONTROL_PERIOD_MS);
        if (!isfinite(observer_roll)) {
            /* Save rejection diagnostics across the balance reset at fault
             * entry. Never switch to a possibly held/jumping raw angle. */
            app_observer_debug_t failed=app_observer_debug;
            enter_fault(APP_FAULT_CONTROL);
            app_observer_debug=failed;
            break;
        }
        /* A held raw angle must not hide a fall seen by the selected estimate.
         * In OFF/SHADOW this is the same raw-angle check as app_fault_check. */
        if (fabsf(observer_roll-app_balance_current_tuning()->upright_rad) >= BALANCE_FALL_ROLL_RAD) {
            app_observer_debug_t failed=app_observer_debug;
            enter_fault(APP_FAULT_FALL);
            app_observer_debug=failed;
            break;
        }
        app_balance_input_t input = {
            .roll_rad = observer_roll,
            .roll_rate_rad_s = driver_imu_data.roll_rate_rad_s,
            .reaction_wheel_speed_rad_s =
                driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm *
                RAD_S_PER_RPM,
            .identification_active = app_identify_active(),
            .previous_final_clipped = saturation.final_continuous_ms != 0U
        };
        const app_balance_tuning_t *tuning = app_balance_current_tuning();
#if APP_MOVING_REFERENCE_ENABLE
        driver_motor_feedback_t rear=driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
        app_moving_bias_input_t bias={
            .rear_enabled=rear_speed_active,
            .rear_output_enabled=rear.enabled, .rear_fault=rear.fault,
            .rear_valid=rear.valid && isfinite(rear.speed_rpm) &&
                now_ms-rear.timestamp_ms<=MOTOR_REAR_FEEDBACK_TIMEOUT_MS &&
                (driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL].status&0x40U),
            .rear_rpm=rear.speed_rpm, .target_rpm=rear_target_rpm,
            .wheel_rad_s=input.reaction_wheel_speed_rad_s+input.roll_rate_rad_s,
            .actual_reference_rad=app_balance_debug.slow_next_rad,
            .guarded=app_identify_active() || input.previous_final_clipped ||
                saturation.base_continuous_ms!=0U ||
                fabsf(input.roll_rate_rad_s)>APP_MOVING_RATE_GATE_RAD_S ||
                (previous_balance_valid &&
                 fabsf(input.roll_rad-app_balance_debug.roll_ref_rad)>APP_MOVING_ANGLE_GATE_RAD)
        };
        app_moving_bias_update(&bias,tuning,CONTROL_PERIOD_MS);
        input.moving_reference_selected=(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED)!=0;
        input.moving_mean_valid=(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID)!=0;
        input.moving_update_allowed=app_moving_bias_update_allowed();
        input.moving_mean_rad_s=app_moving_bias_debug.mean_rad_s;
        input.moving_feedback_valid=bias.rear_valid && bias.rear_output_enabled && !bias.rear_fault;
#endif
        app_control_torque_nm = app_balance_update(&input, CONTROL_PERIOD_MS);
        fault = app_fault_check_torque(app_control_torque_nm);
        if (fault != APP_FAULT_NONE) {
            enter_fault(fault);
            break;
        }
        bool ref_clipped = fabsf(app_balance_debug.roll_ref_rad) >= tuning->roll_reference_limit_rad - 1e-6f ||
                           fabsf(app_balance_debug.rate_ref_rad_s) >= tuning->loop[1].output_limit - 1e-6f;
        if (tuning->lqr.mode!=2 && app_balance_dynamic_mode() == 2U &&
            (app_balance_debug.dynamic_flags & (APP_DYNAMIC_TRIM_CLIPPED |
             APP_DYNAMIC_ROLL_CLIPPED | APP_DYNAMIC_RATE_CLIPPED))) ref_clipped = true;
        float limit = fminf(tuning->loop[2].output_limit, MOTOR_TORQUE_LIMIT_NM);
        float injection = app_identify_update(driver_imu_data.roll_rad, input.roll_rate_rad_s,
            input.reaction_wheel_speed_rad_s / RAD_S_PER_RPM, app_control_torque_nm,
            limit, ref_clipped, now_ms);
        bool base_clip=tuning->lqr.mode==2 ? (app_balance_debug.lqr.flags&APP_LQR_CLIPPED)!=0 : app_balance_dynamic_mode()==2 ?
            (app_balance_debug.dynamic_flags & APP_DYNAMIC_TORQUE_CLIPPED)!=0 :
            app_balance_debug.nominal_raw_nm!=app_balance_debug.nominal_limited_nm;
        float total=app_control_torque_nm+injection;
        bool final_clip=fabsf(total)>limit;
        saturation.base_continuous_ms=base_clip ? saturation.base_continuous_ms+CONTROL_PERIOD_MS : 0;
        saturation.final_continuous_ms=final_clip ? saturation.final_continuous_ms+CONTROL_PERIOD_MS : 0;
        if(base_clip) saturation.base_total_ms+=CONTROL_PERIOD_MS;
        if(final_clip) saturation.final_total_ms+=CONTROL_PERIOD_MS;
        app_control_torque_nm = fmaxf(-limit, fminf(limit, total));
        if (!driver_motor_set_torque(DRIVER_MOTOR_REACTION_WHEEL,
                                     app_control_torque_nm)) {
            enter_fault(APP_FAULT_CONTROL);
            break;
        }
#if APP_BALANCE_LATENCY
        driver_motor_latency_ready(driver_imu_data.sequence, driver_imu_data.publish_cycles);
#endif
        update_rear_outputs(now_ms, &command);
#if APP_MOVING_REFERENCE_ENABLE
        app_moving_bias_feedback(&app_balance_debug,
            app_identify_active() || ref_clipped || base_clip || final_clip ||
            (input.moving_reference_selected && (app_balance_debug.slow_flags&APP_SLOW_MOTION)) ||
            (app_balance_debug.slow_flags&APP_SLOW_SATURATION));
#else
        /* Shadow runs after all actuator decisions. Its outputs never feed
         * balance references, rear commands, or permission/fault logic. */
        driver_motor_feedback_t rear=driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
        app_moving_bias_input_t bias={
            .rear_enabled=rear_speed_active && rear.enabled,
            .rear_valid=rear.valid && !rear.fault &&
                now_ms-rear.timestamp_ms<=MOTOR_REAR_FEEDBACK_TIMEOUT_MS &&
                (driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL].status&0x40U),
            .rear_rpm=rear.speed_rpm, .target_rpm=rear_target_rpm,
            .wheel_rad_s=input.reaction_wheel_speed_rad_s+input.roll_rate_rad_s,
            .actual_reference_rad=app_balance_debug.slow_applied_rad,
            .guarded=app_identify_active() || ref_clipped || base_clip || final_clip ||
                (app_balance_debug.slow_flags&APP_SLOW_SATURATION),
            .proposal_allowed=(app_balance_debug.slow_flags&APP_SLOW_UPDATING)!=0
        };
        app_moving_bias_update(&bias,tuning,CONTROL_PERIOD_MS);
#endif
        break;
    }
    case APP_CONTROL_FAULT:
    default:
        (void)request_balance_stop();
        stop_rear_outputs();
        break;
    }
}
