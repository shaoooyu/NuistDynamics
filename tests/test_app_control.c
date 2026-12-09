#include "debug_hooks_fake.h"
/* Host regression: real control, protection, algorithm and settings;
 * fake sensors, actuators and Flash. No target hardware is required. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_control.h"
#include "app_observer.h"
#include "app_fault.h"
#include "app_storage.h"
#include "config.h"
#include "driver_comm.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_servo.h"
#include "main.h"

volatile driver_imu_data_t driver_imu_data;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;
static uint32_t now, mask;
static bool fail_enable, fail_disable, fail_torque;
static unsigned int enable_calls, disable_calls, torque_calls;
static float sent_torque;
static unsigned rear_enable_calls, rear_disable_calls;
static float rear_sent_torque;
static float rear_sent_speed;
#include "flash_fake.h"

uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __set_PRIMASK(uint32_t value) { mask = value; }

bool driver_motor_stopped(void) { return true; }
bool driver_motor_prepared(void) { return true; }
bool driver_motor_busy(void) { return false; }
void driver_motor_get_diag(driver_motor_diag_t *diag) { *diag = driver_motor_diag; }
bool driver_motor_prepare(void) { return true; }
bool driver_motor_clear_fault(void) { driver_motor_feedback[0].fault = false; return true; }
bool driver_motor_enable(driver_motor_id_t id, bool enable)
{
    if (id == DRIVER_MOTOR_REAR_WHEEL) {
        if (enable) { ++rear_enable_calls; fake_rear_stopped = false; driver_motor_feedback[1].enabled = true; }
        else { ++rear_disable_calls; fake_rear_stopped = true; driver_motor_feedback[1].enabled = false; rear_sent_speed = 0; }
        return true;
    }
    if (id != DRIVER_MOTOR_REACTION_WHEEL) return true;
    if (enable) { ++enable_calls; return !fail_enable; }
    ++disable_calls;
    return !fail_disable;
}
bool driver_motor_set_torque(driver_motor_id_t id, float torque)
{
    assert(isfinite(torque));
    if (id == DRIVER_MOTOR_REAR_WHEEL) { rear_sent_torque = torque; return true; }
    assert(id == DRIVER_MOTOR_REACTION_WHEEL);
    ++torque_calls;
    sent_torque = torque;
    return !fail_torque;
}
bool driver_motor_set_speed(driver_motor_id_t id, float speed)
{
    assert(id == DRIVER_MOTOR_REAR_WHEEL && isfinite(speed));
    if (!driver_motor_feedback[1].enabled) driver_motor_enable(id,true);
    rear_sent_speed = speed;
    return true;
}
bool driver_servo_set_angle(float angle) { (void)angle; return true; }
#include "motor_brake_fake.h"
void driver_comm_get_command(uint32_t now_ms, driver_comm_command_t *command)
{
    (void)now_ms;
    *command = driver_comm_command;
}

static void setup(void)
{
    now = 1000U;
    fail_enable = fail_disable = fail_torque = false;
    enable_calls = disable_calls = torque_calls = 0U;
    rear_enable_calls = rear_disable_calls = 0U;
    rear_sent_torque = 0.0f;
    fake_rear_stopped = fake_rear_prepared = true; fake_rear_busy = false;
    fail_erase = run_during_write = false;
    fail_word = -1;
    memset(flash_data, 0xFF, sizeof(flash_data));
    driver_comm_command = (driver_comm_command_t){0};
    driver_imu_data = (driver_imu_data_t){.timestamp_ms = now, .valid = true};
    driver_motor_feedback[0] = (driver_motor_feedback_t){
        .timestamp_ms = now, .valid = true, .enabled = true};
    driver_motor_feedback[1] = (driver_motor_feedback_t){0};
    app_control_init();
    app_storage_init();
}

static void start(void)
{
    assert(app_control_request_balance(true) == APP_REQUEST_OK);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_ARMING);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);
}

static void expect_fault(uint32_t fault)
{
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT);
    assert(app_fault_flags == fault);
    assert(app_control_torque_nm == 0.0f && sent_torque == 0.0f);
    if (fault == APP_FAULT_OVERSPEED) {
        assert(!app_control_balance_requested());
    } else {
        assert(app_control_clear_fault() != APP_REQUEST_OK);
        assert(app_control_request_balance(false) == APP_REQUEST_OK);
    }
    assert(app_control_clear_fault() == APP_REQUEST_OK);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && app_fault_flags == 0U);
}

static void check_protection(void)
{
    setup(); start();
    driver_imu_data.timestamp_ms = now - IMU_TIMEOUT_MS;
    driver_motor_feedback[0].timestamp_ms = now - MOTOR_TIMEOUT_MS;
    app_control_tick(); /* Inclusive freshness limits. */
    assert(app_control_mode == APP_CONTROL_BALANCE);
    ++now;
    expect_fault(APP_FAULT_IMU_TIMEOUT);

    setup(); start();
    driver_motor_feedback[0].timestamp_ms = now - MOTOR_TIMEOUT_MS - 1U;
    expect_fault(APP_FAULT_MOTOR_TIMEOUT);
    setup(); start();
    driver_motor_feedback[0].enabled = false;
    expect_fault(APP_FAULT_MOTOR_TIMEOUT);
    setup(); start();
    driver_motor_feedback[0].fault = true;
    expect_fault(APP_FAULT_MOTOR_ERROR);
    setup(); start();
    driver_imu_data.roll_rad = NAN;
    expect_fault(APP_FAULT_CONTROL); /* NaN must never reach the driver. */
    setup(); start();
    fail_torque = true;
    expect_fault(APP_FAULT_CONTROL);

    setup();
    now = 5U;
    driver_imu_data.timestamp_ms = UINT32_MAX - 4U;
    driver_motor_feedback[0].timestamp_ms = UINT32_MAX - 4U;
    start(); app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);

    setup();
    driver_motor_feedback[0].fault = true;
    app_control_request_balance(true); app_control_tick();
    expect_fault(APP_FAULT_MOTOR_ERROR);
    assert(enable_calls == 0U); /* Do not enable a known-faulted FOC. */
}

static void check_submission_and_stop(void)
{
    setup();
    fail_torque = true;
    app_control_request_balance(true); app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP);
    fail_torque = false; app_control_tick();
    fail_enable = true;
    expect_fault(APP_FAULT_CONTROL);

    setup();
    driver_motor_feedback[0].valid = false;
    app_control_request_balance(true); app_control_tick();
    for (unsigned int i = 0; i < 200U; ++i) {
        now += CONTROL_PERIOD_MS;
        driver_imu_data.timestamp_ms = now;
        app_control_tick();
        assert(app_control_mode == APP_CONTROL_ARMING);
    }
    assert(enable_calls == 0U); /* Unknown wheel speed must not be enabled. */
    app_control_request_balance(false); app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP);

    setup(); start();
    fail_disable = true;
    driver_imu_data.valid = false;
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT && disable_calls == 1U);
    app_control_tick(); assert(disable_calls == 2U);
    app_control_request_balance(false); assert(app_control_clear_fault() == APP_REQUEST_OK);
    app_control_request_balance(true); app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && disable_calls == 3U);
    fail_disable = false;
    driver_imu_data.valid = true;
    app_control_tick(); assert(app_control_mode == APP_CONTROL_ARMING);
    assert(disable_calls == 4U);
    app_control_request_balance(false);
    assert(disable_calls == 5U);
    app_control_tick(); app_control_tick();
    assert(disable_calls == 5U); /* Accepted disable is not repeatedly sent. */

    setup(); start();
    driver_imu_data.valid = false;
    app_control_request_balance(false); app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && app_fault_flags == 0U);
}

static void check_parameters_and_reset(void)
{
    setup();
    app_balance_tuning_t tuning, actual;
    app_storage_get_tuning(&tuning);
    tuning.loop[1].kp = 2.0f;
    tuning.loop[2].kp = 1.0f;
    tuning.loop[2].ki = 1.0f;
    tuning.loop[2].output_limit = MOTOR_TORQUE_LIMIT_NM;
    tuning.upright_rad = 0.01f;
    assert(app_storage_apply_tuning(&tuning));
    start(); app_control_tick();
    assert(fabsf(sent_torque - (-0.02004f)) < 1e-6f);
    assert(app_balance_rate_pid.integral < 0.0f);
    assert(!app_storage_apply_tuning(&tuning));
    app_control_request_balance(false); app_control_tick();
    assert(app_balance_rate_pid.integral == 0.0f);
    app_storage_get_tuning(&actual);
    assert(memcmp(&actual, &tuning, sizeof(tuning)) == 0);
    start(); app_control_tick();
    assert(fabsf(sent_torque - (-0.02004f)) < 1e-6f);
    app_control_request_balance(false); app_control_tick();

    assert(app_control_begin_parameter_update());
    unsigned int before = torque_calls;
    assert(app_control_request_balance(true) != APP_REQUEST_OK);
    assert(!app_control_balance_requested());
    app_control_tick(); assert(torque_calls == before);
    assert(!app_storage_apply_tuning(&tuning));
    app_control_end_parameter_update();
    fail_erase = true;
    assert(app_storage_save(1U, &tuning) == APP_STORAGE_IO_ERROR);
    start(); /* A failed save must release the update guard. */
    app_control_request_balance(false); app_control_tick();
    fail_erase = false;
    run_during_write = true;
    assert(app_storage_save(1U, &tuning) == APP_STORAGE_OK);
    app_control_init(); app_storage_init();
    app_storage_get_tuning(&actual);
    assert(memcmp(&actual, &tuning, sizeof(tuning)) == 0);
}

static void refresh(void)
{
    driver_imu_data.timestamp_ms = now;
    driver_motor_feedback[0].timestamp_ms = now;
}

static void check_motion_limits(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        setup();
        driver_imu_data.roll_rad = sign * BALANCE_ARM_ROLL_RAD;
        app_control_request_balance(true); app_control_tick();
        expect_fault(APP_FAULT_FALL);
        assert(enable_calls == 0U);

        setup();
        driver_motor_feedback[0].speed_rpm = sign * WHEEL_ARM_SPEED_RPM;
        app_control_request_balance(true); app_control_tick();
        expect_fault(APP_FAULT_OVERSPEED);
        assert(enable_calls == 0U);

        setup(); start();
        driver_imu_data.roll_rad = sign * BALANCE_FALL_ROLL_RAD;
        expect_fault(APP_FAULT_FALL);
        setup(); start();
        driver_motor_feedback[0].speed_rpm = sign * WHEEL_TRIP_SPEED_RPM;
        expect_fault(APP_FAULT_OVERSPEED);
    }
    setup(); start();
    driver_motor_feedback[0].speed_rpm = NAN; expect_fault(APP_FAULT_CONTROL);
    setup(); start();
    driver_imu_data.roll_rate_rad_s = INFINITY; expect_fault(APP_FAULT_CONTROL);

    setup();
    app_balance_tuning_t tuning;
    app_storage_get_tuning(&tuning);
    tuning.upright_rad = 0.02f;
    assert(app_storage_apply_tuning(&tuning));
    driver_imu_data.roll_rad = 0.02f + BALANCE_ARM_ROLL_RAD * 0.9f;
    start(); /* Arming angle is relative to the calibrated upright. */

    setup(); driver_motor_feedback[0].valid = false;
    now = UINT32_MAX - 499U; refresh();
    app_control_request_balance(true); app_control_tick();
    now += ARMING_TIMEOUT_MS - 1U; refresh(); app_control_tick();
    assert(app_control_mode == APP_CONTROL_ARMING && enable_calls == 0U);
    ++now; refresh(); expect_fault(APP_FAULT_ARMING_TIMEOUT);
}

static void check_observer_rejection(void)
{
    for(unsigned mode=1;mode<=2;++mode) {
        setup();
        app_balance_tuning_t t;
        app_storage_get_tuning(&t); t.observer.mode=(float)mode;
        assert(app_storage_apply_tuning(&t));
        start(); app_control_tick(); /* seed at zero */
        driver_imu_data.roll_rad=.035f; /* inconsistent >1 deg, below fall trip */
        ++driver_imu_data.sequence;
        now+=2; refresh(); app_control_tick();
        assert(app_observer_debug.flags & APP_OBSERVER_UNCERTAIN);
        assert(app_observer_debug.flags & APP_OBSERVER_LIMIT);
        if(mode==1) {
            assert(app_control_mode==APP_CONTROL_BALANCE && app_fault_flags==0);
            assert(isfinite(sent_torque));
        } else {
            assert(app_control_mode==APP_CONTROL_FAULT && app_fault_flags==APP_FAULT_CONTROL);
            assert(sent_torque==0 && app_control_torque_nm==0 && disable_calls>0);
            /* Fault diagnostics survive balance reset and subsequent FAULT ticks. */
            app_control_tick();
            assert(app_observer_debug.flags & APP_OBSERVER_UNCERTAIN);
            assert(app_control_clear_fault()!=APP_REQUEST_OK);
            app_control_request_balance(false);
            assert(app_control_clear_fault()==APP_REQUEST_OK);
            app_control_tick();
            assert(app_control_mode==APP_CONTROL_STOP && app_observer_debug.flags==0);
        }
    }
}

static void check_observer_timeout_and_fall(void)
{
    setup();
    app_balance_tuning_t t;
    app_storage_get_tuning(&t); t.observer.mode=2;
    assert(app_storage_apply_tuning(&t));
    start(); app_control_tick();
    driver_imu_data.roll_rate_rad_s=.01f*0.01745329252f;
    unsigned disables=disable_calls;
    for(unsigned n=0;n<15000;++n) {
        now+=2; refresh(); ++driver_imu_data.sequence; app_control_tick();
        assert(app_control_mode==APP_CONTROL_BALANCE && app_fault_flags==0);
        assert(isfinite(sent_torque) && disable_calls==disables);
    }
    assert(app_observer_debug.flags & APP_OBSERVER_PREDICTION_TIMEOUT);
    /* An actual missing IMU stream must still stop immediately. */
    now+=IMU_TIMEOUT_MS+1;
    expect_fault(APP_FAULT_IMU_TIMEOUT);

    /* Raw stays below the fall threshold, but ON estimate crosses it. Seed
     * inside the threshold after arming, with <1 deg observer disagreement. */
    for(unsigned mode=1;mode<=2;++mode) {
        setup(); app_storage_get_tuning(&t); t.observer.mode=(float)mode;
        assert(app_storage_apply_tuning(&t)); start();
        driver_imu_data.roll_rad=BALANCE_FALL_ROLL_RAD-.001f;
        app_control_tick();
        driver_imu_data.roll_rate_rad_s=1.0f;
        now+=2; refresh(); ++driver_imu_data.sequence; app_control_tick();
        if(mode==1) assert(app_control_mode==APP_CONTROL_BALANCE && app_fault_flags==0);
        else {
            assert(app_control_mode==APP_CONTROL_FAULT && app_fault_flags==APP_FAULT_FALL);
            assert(sent_torque==0 && disable_calls>0);
        }
    }
}

static void check_rear_bench_flow(void)
{
    setup(); start();
    driver_comm_command = (driver_comm_command_t){
        .valid = true, .run = true, .timestamp_ms = now,
        .rear_motor_speed_rpm = 50.0f
    };
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE && rear_enable_calls == 0U);

    setup();
    driver_motor_feedback[0].enabled = false;
    assert(app_control_rear_prepare() == NULL);
    assert(app_control_mode == APP_CONTROL_REAR_TEST && !app_control_balance_requested());
    assert(app_control_request_balance(true) == APP_REQUEST_WRONG_MODE);
    fake_rear_busy = false;
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && rear_disable_calls == 1U);
    app_control_tick();
    assert(app_control_request_balance(true) == APP_REQUEST_OK);

    setup();
    driver_motor_feedback[0].enabled = false;
    assert(app_control_rear_arm() == NULL && rear_enable_calls == 1U);
    driver_motor_feedback[1] = (driver_motor_feedback_t){
        .timestamp_ms = now, .valid = true, .enabled = true};
    assert(app_control_rear_torque(MOTOR_REAR_TORQUE_LIMIT_NM * 0.5f, 250U) == NULL);
    assert(fabsf(rear_sent_torque - MOTOR_REAR_TORQUE_LIMIT_NM * 0.5f) < 1e-6f);
    assert(app_control_rear_torque(MOTOR_REAR_TORQUE_LIMIT_NM * 1.1f, 250U) != NULL);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_REAR_TEST && rear_disable_calls == 0U);
    now += 250U; app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && rear_disable_calls == 1U);
    app_control_tick();
    assert(app_control_request_balance(true) == APP_REQUEST_OK);

    setup();
    driver_motor_feedback[0].enabled = false;
    assert(app_control_rear_arm() == NULL);
    now += MOTOR_REAR_TEST_MAX_MS; app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP && rear_disable_calls == 1U);
}

static void rear_refresh_tick(uint32_t ms)
{
    now += ms; refresh();
    driver_motor_feedback[1].timestamp_ms=now;
    app_control_tick();
}

static void check_rear_speed_flow(void)
{
    setup(); driver_motor_feedback[0].enabled=false;
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(!app_control_rear_speed(60,1000)); /* Auto ARM, no IMU required. */
    assert(app_control_mode==APP_CONTROL_REAR_TEST && rear_enable_calls==1);
    app_control_tick(); assert(rear_sent_torque==0);
    rear_refresh_tick(20);
    assert(rear_sent_torque==0 && rear_sent_speed==60 && app_control_rear_status().ready);
    assert(app_control_rear_speed(NAN,1000));
    assert(app_control_rear_speed(MOTOR_REAR_SPEED_LIMIT_RPM,1000));
    assert(app_control_rear_speed(60,MOTOR_REAR_TEST_MAX_MS+1U));
    assert(app_control_rear_speed(60,MOTOR_REAR_TEST_MAX_MS+1U));
    assert(app_control_rear_torque(.02f,100)); /* No unannounced switch to torque. */
    assert(!app_control_rear_speed(-60,100));
    rear_refresh_tick(20); assert(rear_sent_speed==-60 && rear_sent_torque==0);
    rear_refresh_tick(80);
    assert(app_control_mode==APP_CONTROL_STOP && rear_sent_torque==0);
    assert(!app_control_rear_status().speed_active);
    app_control_tick();
    assert(!app_control_rear_speed(0,1000)); app_control_tick();
    driver_motor_feedback[1].speed_rpm=NAN;
    app_control_tick(); assert(app_control_mode==APP_CONTROL_STOP && rear_sent_torque==0);

    /* Serial speed alongside balance. Rear stop leaves balance enabled. */
    setup(); start();
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(!app_control_rear_speed(50,1000));
    app_control_tick(); rear_refresh_tick(20);
    assert(app_control_mode==APP_CONTROL_BALANCE && rear_sent_speed==50 && rear_sent_torque==0);
    unsigned disabled=disable_calls;
    app_control_rear_stop(); app_control_tick();
    assert(app_control_mode==APP_CONTROL_BALANCE && disable_calls==disabled && rear_sent_torque==0);
    assert(!app_control_rear_speed(-50,1000)); app_control_tick(); rear_refresh_tick(20);
    assert(rear_sent_speed==-50 && rear_sent_torque==0);
    app_control_request_balance(false); app_control_tick();
    assert(app_control_mode==APP_CONTROL_STOP && !driver_motor_feedback[1].enabled && rear_sent_torque==0);

    /* Rear failure stops propulsion only; a global fall stops both motors. */
    setup(); start(); driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(!app_control_rear_speed(50,1000)); app_control_tick(); rear_refresh_tick(20);
    driver_motor_feedback[1].timestamp_ms=now-MOTOR_REAR_FEEDBACK_TIMEOUT_MS-1;
    app_control_tick(); assert(app_control_mode==APP_CONTROL_BALANCE && rear_sent_torque==0);
    app_control_tick(); driver_motor_feedback[1].timestamp_ms=now;
    assert(!app_control_rear_speed(50,1000)); app_control_tick(); rear_refresh_tick(20);
    driver_imu_data.roll_rad=BALANCE_FALL_ROLL_RAD;
    app_control_tick(); assert(app_control_mode==APP_CONTROL_FAULT && rear_sent_torque==0);

    /* Existing host data model: command watchdog, STOP override and rearm. */
    setup(); start(); driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    driver_comm_command=(driver_comm_command_t){.valid=true,.run=true,.timestamp_ms=now,.rear_motor_speed_rpm=40};
    app_control_tick(); rear_refresh_tick(20);
    assert(rear_enable_calls==1 && rear_sent_speed==40 && rear_sent_torque==0);
    app_control_rear_stop(); app_control_tick(); app_control_tick();
    assert(rear_enable_calls==1 && app_control_rear_status().host_inhibited);
    driver_comm_command.run=false; app_control_tick();
    driver_comm_command.run=true; driver_comm_command.timestamp_ms=now; app_control_tick();
    assert(rear_enable_calls==2);
    rear_refresh_tick(20); driver_comm_command.timestamp_ms=now-COMMAND_TIMEOUT_MS-1;
    app_control_tick(); assert(rear_sent_torque==0 && !driver_motor_feedback[1].enabled);
    assert(app_control_mode==APP_CONTROL_BALANCE);
}

static void check_rear_continuous(void)
{
    setup(); driver_motor_feedback[0].enabled=false;
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(app_control_rear_status().setpoint_rpm==20.0f);
    assert(!app_control_rear_speed(20,0));
    app_control_tick(); rear_refresh_tick(20);
    assert(app_control_rear_status().continuous);
    /* No command lease timeout, including beyond the finite-test maximum
     * and across the millisecond clock wrap. Feedback stays fresh. */
    rear_refresh_tick(MOTOR_REAR_TEST_MAX_MS+1000U);
    assert(app_control_rear_status().speed_active && rear_sent_speed==20);
    now=UINT32_MAX-10U; rear_refresh_tick(2); rear_refresh_tick(20);
    assert(app_control_rear_status().speed_active);
    assert(!app_control_rear_set_target(-25.5f)); rear_refresh_tick(2);
    assert(rear_sent_speed==-25.5f && app_control_rear_status().continuous);
    assert(app_control_rear_set_target(NAN));
    assert(app_control_rear_set_target(MOTOR_REAR_SPEED_LIMIT_RPM));
    assert(app_control_rear_status().setpoint_rpm==-25.5f);
    /* Editing a timed run never extends its original deadline. */
    assert(!app_control_rear_speed(30,100)); rear_refresh_tick(60);
    assert(!app_control_rear_set_target(35)); rear_refresh_tick(39);
    assert(app_control_rear_status().speed_active && !app_control_rear_status().continuous);
    rear_refresh_tick(1);
    assert(!app_control_rear_status().speed_active && app_control_rear_status().setpoint_rpm==35);
    rear_refresh_tick(2);
    assert(!app_control_rear_speed(0,0)); rear_refresh_tick(20);
    assert(app_control_rear_status().speed_active && rear_sent_speed==0);
    app_control_rear_stop(); rear_refresh_tick(2);
    assert(!app_control_rear_status().continuous && app_control_mode==APP_CONTROL_STOP);
    assert(!app_control_rear_speed(20,0)); rear_refresh_tick(20);
    driver_motor_feedback[1].timestamp_ms=now-MOTOR_REAR_FEEDBACK_TIMEOUT_MS-1U;
    app_control_tick();
    assert(!app_control_rear_status().speed_active && app_control_mode==APP_CONTROL_STOP);
    /* Rear-only STOP while balancing must leave balance requested. */
    setup(); start(); driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(!app_control_rear_speed(20,0)); rear_refresh_tick(20);
    app_control_rear_stop(); app_control_tick();
    assert(app_control_mode==APP_CONTROL_BALANCE && app_control_balance_requested());
    assert(!app_control_rear_status().speed_active);
    puts("Rear continuous: long run, wrap, shared target, finite deadline, stop and feedback loss PASS");
}

int main(void)
{
    check_protection();
    check_submission_and_stop();
    check_parameters_and_reset();
    check_motion_limits();
    check_observer_rejection();
    check_observer_timeout_and_fall();
    check_rear_bench_flow();
    check_rear_speed_flow();
    check_rear_continuous();
    puts("Control/fault/settings regression checks passed");
    return 0;
}
