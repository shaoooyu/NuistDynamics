/* Real capture/console/control with hardware fakes. The optional SPI policy
 * fixture belongs to a different branch and is not present in this firmware. */
#define COMM_SERVO_FAKE_H
#define main legacy_main
#include "test_console_control.c"
#undef main
#include "app_config.h"
#include "app_storage.h"
#include "flash_fake.h"

static void init_moving(void) {
    setup(); memset(flash_data,255,sizeof(flash_data)); app_storage_init();
    app_balance_tuning_t c=*app_balance_current_tuning();
    c.dynamic.mode=2; c.filter.mode=2; c.slow.mode=2; c.observer.mode=2;
    assert(!app_config_publish(&c));
    command("ident configure 1\n"); used=0;
    command("@9001 ident record moving\n");
    assert(app_capture_moving() && app_capture_binary_schema()==7);
    assert(app_control_mode==APP_CONTROL_STOP); /* Recording never starts motors. */
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
}
static void tick_moving(unsigned n,bool consume) {
    now+=2; test_dwt.CYCCNT+=340000;
    driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
    driver_imu_data.publish_cycles=test_dwt.CYCCNT; ++driver_imu_data.sequence;
    driver_imu_data.roll_rad=.0001f*sinf(n*.02f);
    driver_imu_data.roll_rate_rad_s=.001f*cosf(n*.02f);
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now,.speed_rpm=19.5f};
    driver_motor_protocol_feedback[1].status=0x40;
    driver_motor_protocol_feedback[1].rpm_x10=195;
    driver_motor_diag.speed_mode=true; driver_motor_diag.tx_control=1;
    driver_motor_diag.last_control_rpm_x10=n<250 ? 0:200;
    if(n>=750) driver_motor_diag.last_control_rpm_x10=0;
    if(n>=400 && n<500) driver_motor_feedback[1].timestamp_ms=now-100;
    if(n>=500 && n<600) driver_motor_protocol_feedback[1].status=0;
    app_capture_control_begin(); app_control_tick(); app_capture_control_end();
    if(consume) for(unsigned k=0;k<12;++k) app_debug_process();
}
static void save(const char *name) {
    FILE *f=fopen(name,"wb");assert(f);assert(fwrite(output,1,used,f)==used);fclose(f);
}
int main(void) {
    init_moving();
    for(unsigned n=0;n<1000;++n) {
        tick_moving(n,true);
        if(n==100) command("@10001 capture mark 1\n");
    }
    assert(app_control_mode==APP_CONTROL_BALANCE);
    command("@9002 capture stop\n");
    assert(app_capture_status().state==APP_CAPTURE_DONE);
    assert(app_control_mode==APP_CONTROL_BALANCE);
    assert(!app_capture_mark(99));save("build/moving_normal.bin");
    /* Saturated UART: both queues drop bounded records; main loop drains safely. */
    init_moving(); tx_busy=true;
    for(unsigned n=0;n<1000;++n) tick_moving(n,false);
    assert(app_capture_status().dropped>0);
    tx_busy=false; command("@9002 capture stop\n");
    assert(app_capture_status().state==APP_CAPTURE_DONE);save("build/moving_overflow.bin");
    /* Invalid markers do not turn into successful zero-valued labels. */
    init_moving(); command("capture mark -1\n"); command("capture mark 1x\n");
    for(unsigned n=0;n<25;++n) tick_moving(n,true);
    for(unsigned n=0;n<30;++n) (void)app_capture_mark(n);
    command("output cancel\n");save("build/moving_cancel.bin");
    assert(mask==0);puts("Moving capture: cadence, stale/invalid rear data, markers, overflow, cancel PASS");
    return 0;
}
