/* Identical sensor/command replay with capture off, draining, or backlogged.
 * Real controller/observer/recorder; hardware is the existing console fixture. */
#define COMM_SERVO_FAKE_H
#define driver_motor_prepared_for fixture_prepared_for
#define main legacy_console_main
#include "test_console_control.c"
#undef main
#undef driver_motor_prepared_for
#include "app_moving_bias.h"
#include "flash_fake.h"
bool driver_motor_prepared_for(driver_motor_id_t id) {
    return id==DRIVER_MOTOR_REAR_WHEEL || fixture_prepared_for(id);
}
enum { REPLAY_TICKS=8500 };
typedef struct {
    float torque, reference, rear_target;
    uint32_t bias_flags, slow_flags;
    app_momentum_debug_t momentum;
    bool valid, rear_active;
} result_t;
static result_t baseline[REPLAY_TICKS];

static void replay(unsigned capture_mode) {
    setup();
    app_balance_tuning_t c=*app_balance_defaults();
    c.dynamic.mode=c.filter.mode=c.observer.mode=c.slow.mode=2;
    c.momentum.mode=2;
    c.upright_rad=0;
    app_balance_configure(&c);
    assert(app_identify_configure(1));
    if (capture_mode) assert(app_capture_moving_start());
    driver_imu_data.roll_rad=0;
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
    app_control_tick(); app_control_tick();
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    assert(!app_control_rear_speed(20,0));
    bool coordinated=false;
    for(unsigned n=0;n<REPLAY_TICKS;++n) {
        now+=2; test_dwt.CYCCNT+=340000;
        driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
        driver_imu_data.publish_cycles=test_dwt.CYCCNT; ++driver_imu_data.sequence;
        float phase=n*.002f*3.14159265359f/3;
        driver_imu_data.roll_rad=.0018f*sinf(phase);
        driver_imu_data.roll_rate_rad_s=.0018f*3.14159265359f/3*cosf(phase);
        driver_motor_feedback[0].speed_rpm=1800;
        bool rear_on=n<7500;
        driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.enabled=rear_on,
            .speed_rpm=rear_on ? 20:0,.timestamp_ms=now};
        driver_motor_protocol_feedback[1].status=0x40;
        driver_motor_protocol_feedback[1].rpm_x10=rear_on ? 200:0;
        if(n==7500) app_control_rear_stop();
        app_balance_debug_t previous=app_balance_debug;
        app_capture_control_begin();
        /* Sampling must never mutate the state consumed by the controller. */
        assert(memcmp(&previous,&app_balance_debug,sizeof(previous))==0);
        app_control_tick(); app_capture_control_end();
        assert(app_control_mode==APP_CONTROL_BALANCE);
        app_control_rear_status_t rear=app_control_rear_status();
        result_t r={0};
        r.torque=app_control_torque_nm;r.reference=app_balance_debug.slow_next_rad;
        r.rear_target=rear.target_rpm;
        r.bias_flags=app_moving_bias_debug.flags;
        r.slow_flags=app_balance_debug.slow_flags;r.valid=app_balance_debug.valid;
        r.momentum=app_balance_debug.momentum;
        coordinated|=(r.momentum.flags&APP_MOMENTUM_COORDINATING)!=0;
        r.rear_active=rear.speed_active;
        if(!capture_mode) baseline[n]=r;
        else assert(memcmp(&baseline[n],&r,sizeof(r))==0);
        if(capture_mode==1) {
            uint8_t payload[APP_CAPTURE_DYNAMIC_PAYLOAD_SIZE],aux[64];
            if(app_capture_stream_peek_binary(payload)) app_capture_stream_advance();
            while(app_capture_aux_peek(aux,0)) app_capture_aux_advance();
        }
    }
    assert(coordinated);
    if(capture_mode==2) assert(app_capture_status().dropped>0);
    if(capture_mode) app_capture_clear();
    app_control_request_balance(false);app_control_tick();
    assert(!app_balance_debug.valid);
}
int main(void) {
    for(unsigned capture=0;capture<3;++capture) replay(capture);
    puts("Capture isolation: no capture/draining/backlogged, 25500 ticks PASS");
}
