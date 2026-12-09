/* Real owner/console/balance integration; rear preparation independent of the
 * reaction wheel, matching the real driver's per-motor lifecycle. */
#define COMM_SERVO_FAKE_H
#define driver_motor_stopped_for fixture_stopped_for
#define driver_motor_prepared_for fixture_prepared_for
#define main legacy_console_main
#include "test_console_control.c"
#undef main
#undef driver_motor_prepared_for
#undef driver_motor_stopped_for
#include "app_moving_bias.h"
#include "app_storage.h"
#include "flash_fake.h"
static bool rear_fault;
bool driver_motor_stopped_for(driver_motor_id_t id) {
    return id==DRIVER_MOTOR_REAR_WHEEL ? !driver_motor_feedback[1].enabled : fixture_stopped_for(id);
}
bool driver_motor_prepared_for(driver_motor_id_t id) {
    return id==DRIVER_MOTOR_REAR_WHEEL || fixture_prepared_for(id);
}
static uint32_t rear_age_ms;
static void tick(float rpm, bool rear_on, bool fresh) {
    now+=2;
    driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
    driver_imu_data.roll_rad=0; driver_imu_data.roll_rate_rad_s=.01f;
    driver_motor_feedback[0].speed_rpm=190;
    driver_motor_protocol_feedback[0].status=0xe7;
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.enabled=rear_on,.fault=rear_fault,
        .speed_rpm=rpm,.timestamp_ms=fresh ? now-rear_age_ms : now-100};
    driver_motor_protocol_feedback[1].status=0x40;
    app_control_tick(); assert(app_control_mode==APP_CONTROL_BALANCE);
}
int main(void) {
    setup(); memset(flash_data,255,sizeof(flash_data));app_storage_init();
    app_balance_tuning_t c=*app_balance_defaults();
    c.dynamic.mode=c.filter.mode=c.slow.mode=2; c.slow.ki=2.2e-6f;
    c.slow.limit_rad=.0034906585f;c.slow.slew_rad_s=.000104719755f;
    app_balance_configure(&c);
    driver_imu_data.roll_rad=0;
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
    app_control_tick();app_control_tick();
    tick(0,false,true);
    assert(app_control_rear_ground(0,100));
    assert(app_control_rear_ground(20,0));
    command("@650 rear ground 60 5000 -1\n");
    assert(strstr(output, "id=650 result=error rear=1 code=REAR_RANGE"));
    command("@651 rear ground 60 5000 2 excess\n");
    assert(strstr(output, "id=651 result=error rear=1 code=REAR_RANGE"));
    for (int dir = -1; dir <= 1; dir += 2) {
        command(dir > 0 ? "@652 rear ground 60 9000 2\n" : "@653 rear ground -60 9000 2\n");
        assert(app_control_rear_status().target_rpm == dir*60);
        for (unsigned i=0; i<350; ++i) tick(dir*60,true,true);
        assert(!app_control_rear_status().ground_braking);
        for (unsigned i=0; i<150; ++i) tick(dir*60,true,true);
        assert(app_control_rear_status().ground_braking);
        for (unsigned i=0; i<2500; ++i) tick(dir*60,true,true);
        assert(!app_control_rear_status().speed_active);
        tick(0,false,true);
    }
    assert(!app_control_rear_ground(-20,100));
    assert(app_control_rear_ground(30,100) && app_control_rear_speed(40,0) && app_control_rear_set_target(40));
    for (unsigned i=0;i<49;++i) tick(-20,true,true);
    assert(app_control_rear_status().target_rpm == -20);
    tick(-20,true,true);
    assert(app_control_rear_status().ground_braking && app_control_rear_status().target_rpm == 0);
    for (unsigned i=0;i<70;++i) tick(1,true,true);
    /* Repeated reads of the same low-speed frame add no quiet time.
     * A 62 ms gap is still fresh under the fault timeout, but breaks dwell. */
    for (unsigned i=1;i<=30;++i) { rear_age_ms=i*2; tick(0,true,true); }
    assert(app_control_rear_status().speed_active);
    rear_age_ms=0;
    tick(0,true,true);
    assert(app_control_rear_status().speed_active);
    for (unsigned i=0;i<40;++i) tick(1,true,true);
    tick(-3,true,true); /* An out-of-band sample restarts the dwell. */
    for (unsigned i=0;i<100;++i) tick(-2,true,true);
    assert(app_control_rear_status().speed_active);
    tick(1,true,true); assert(!app_control_rear_status().speed_active);
    tick(0,false,true);
    assert(!app_control_rear_ground(20,100));
    for (unsigned i=0;i<2549;++i) tick(10,true,true);
    assert(app_control_rear_status().speed_active);
    tick(10,true,true); tick(0,false,true);
    assert(!app_control_rear_status().speed_active);
    assert(!app_control_rear_ground(20,100));
    for (unsigned i=0;i<55;++i) tick(0,true,true);
    tick(0,true,false);
    assert(!app_control_rear_status().speed_active);
    tick(0,false,true);
    assert(!app_control_rear_ground(20,100));
    app_control_rear_stop(); tick(0,false,true);
    assert(!app_control_rear_status().ground_braking && !app_control_rear_status().speed_active);
    assert(!app_control_rear_speed(30,0));
    for(unsigned i=0;i<4000;++i) tick(30,true,true);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_ON);
    assert(app_moving_bias_debug.flags&APP_BIAS_INTEGRATING);
    assert(app_balance_debug.slow_next_rad<-.00005f);
    float saved=app_balance_debug.slow_next_rad;
    assert(!app_control_rear_speed(20,0));
    tick(30,true,true);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CYCLE_VALID));
    assert(app_balance_debug.slow_next_rad==saved);
    for(unsigned i=0;i<3700;++i) tick(20,true,true);
    assert(app_balance_debug.slow_next_rad<saved);
    saved=app_balance_debug.slow_next_rad;
    rear_fault=true;
    tick(20,true,false); // stale feedback also requests rear stop in real owner
    assert(app_balance_debug.slow_next_rad==saved);
    assert(app_moving_bias_debug.flags&APP_BIAS_CONTROL_ON);
    for(unsigned i=0;i<700;++i) tick(20,false,true);
    assert(app_balance_debug.slow_next_rad==saved);
    for(unsigned i=0;i<550;++i) tick(0,false,true);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_SELECTED));
    assert(app_moving_bias_debug.flags&APP_BIAS_REAR_FAULT);
    assert(driver_motor_feedback[1].fault); // observer logic does not clear drive fault
    assert(app_balance_debug.slow_next_rad==saved);
    app_control_request_balance(false);app_control_tick();
    assert(app_control_mode==APP_CONTROL_STOP);
    assert(!(app_moving_bias_debug.flags&APP_BIAS_CONTROL_ON));
    puts("Moving owner integration: actual ON, command changes, stale coast, stop/reset PASS");
}
