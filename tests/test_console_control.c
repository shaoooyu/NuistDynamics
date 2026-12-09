/* Real console + control + PID: fault hook must preserve the pre-stop command. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "main.h"
#include "app_debug.h"
#include "app_capture.h"
#include "app_control.h"
#include "app_balance.h"
#include "app_fault.h"
#include "app_identify.h"
#include "driver_uart.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_comm.h"
#include "config.h"

test_dwt_t test_dwt;
test_core_debug_t test_core_debug;
uint32_t SystemCoreClock = 170000000U;
volatile driver_imu_data_t driver_imu_data;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;
/* Diagnostic peer boundary: foreground receives words, never motor commands. */
static unsigned fake_trace_state, fake_trace_requests, fake_trace_starts;
static uint32_t fake_trace_value, fake_trace_error;
static uint16_t fake_trace_generation=7, fake_trace_samples=512;
static bool fake_trace_frozen=true, fake_trace_hang, fake_trace_extended;
bool driver_motor_trace_request(uint16_t word,uint16_t generation) {
    ++fake_trace_requests;
    fake_trace_state=fake_trace_hang ? 1U : 2U;
    fake_trace_value=0;
    if (fake_trace_error) {fake_trace_state=3;fake_trace_value=fake_trace_error;return true;}
    if (word==0xfffeU) fake_trace_value=((uint32_t)fake_trace_generation<<16)|0x2000U|
        (fake_trace_frozen ? 0x1800U : 0x400U)|fake_trace_samples|(fake_trace_extended ? 0x8000U : 0U);
    else if (generation!=fake_trace_generation) {fake_trace_state=3;fake_trace_value=4;}
    else if (word==0xfff9U) fake_trace_value=(3U<<16) | 24500U;
    else if (word==0xffffU || word==0xfffcU || word==0xfffbU || word==0xfffaU) {++fake_trace_starts;fake_trace_value=++fake_trace_generation;}
    else if (fake_trace_extended && word>=0x8000U && word<0x8200U)
        fake_trace_value=((uint32_t)(uint16_t)-2500<<16)|(uint16_t)-300;
    else if (word<11U) {
        uint32_t h[11]={1,2,fake_trace_samples,512,4,1,8192,1378,50000,0,UINT32_MAX};fake_trace_value=h[word];
    } else {
        unsigned row=(word-11U)/6U, part=(word-11U)%6U;
        uint32_t p[6]={1000+row*4,(uint32_t)-321,(3U<<16)|((8100+row)%8192),
            ((uint32_t)(uint16_t)-5000<<16)|1234U,((uint32_t)(uint16_t)-12<<16)|(uint16_t)-4999,
            (300U<<16)|(uint16_t)-4980};fake_trace_value=p[part];
    }
    return true;
}
unsigned driver_motor_trace_poll(uint32_t *v) {*v=fake_trace_value;return fake_trace_state;}
void driver_motor_trace_cancel(void) {fake_trace_state=0;}
static uint32_t now = 100U, mask;
static bool stopped = true, prepared = true, busy, tx_busy, fail_clear, auto_stop_ack = true;
static bool queued_uart;
static unsigned uart_pending;
static char input[128], output[262144];
static size_t available, used;
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __set_PRIMASK(uint32_t v) { mask = v; }
bool driver_uart_init(void) { return true; }
void driver_uart_discard_rx(void) { available = 0U; }
void driver_uart_get_stats(driver_uart_stats_t *s) { *s = (driver_uart_stats_t){.rx_running = true, .tx_busy = tx_busy}; }
void driver_uart_process(void) {}
bool driver_uart_can_write(void) { return queued_uart ? uart_pending<2U : !tx_busy; }
uint16_t driver_uart_read(uint8_t *out, uint16_t size) {
    size_t n = available < size ? available : size;
    memcpy(out, input, n); memmove(input, input + n, available - n); available -= n; return (uint16_t)n;
}
bool driver_uart_write(const uint8_t *data, uint16_t size) {
    if (!driver_uart_can_write()) return false;
    assert(used + size < sizeof(output)); memcpy(output + used, data, size); used += size; output[used] = '\0';
    if(queued_uart) {++uart_pending;tx_busy=true;}
    return true;
}
bool driver_uart_puts(const char *s) { return driver_uart_write((const uint8_t *)s, (uint16_t)strlen(s)); }
bool driver_motor_stopped(void) { return stopped && !busy; }
bool driver_motor_prepared(void) { return stopped && !busy && prepared; }
bool driver_motor_busy(void) { return busy; }
bool driver_motor_prepare(void) { busy = true; return true; }
bool driver_motor_clear_fault(void) { if (fail_clear) return false; driver_motor_feedback[0].fault = false; return true; }
void driver_motor_get_diag(driver_motor_diag_t *d) { *d = driver_motor_diag; }
bool driver_motor_stopped_for(driver_motor_id_t id) { (void)id; return driver_motor_stopped(); }
bool driver_motor_prepared_for(driver_motor_id_t id) { (void)id; return driver_motor_prepared(); }
bool driver_motor_busy_for(driver_motor_id_t id) { (void)id; return driver_motor_busy(); }
bool driver_motor_present_for(driver_motor_id_t id) { (void)id; return true; }
bool driver_motor_prepare_for(driver_motor_id_t id) { (void)id; return driver_motor_prepare(); }
bool driver_motor_clear_fault_for(driver_motor_id_t id) { (void)id; return driver_motor_clear_fault(); }
void driver_motor_get_diag_for(driver_motor_id_t id, driver_motor_diag_t *d)
{ (void)id; driver_motor_get_diag(d); }
bool driver_motor_enable(driver_motor_id_t id, bool enable) {
    if (id == DRIVER_MOTOR_REACTION_WHEEL) { stopped = !enable && auto_stop_ack; if (!enable) busy = false; driver_motor_feedback[0].enabled = enable; }
    return true;
}
bool driver_motor_set_torque(driver_motor_id_t id, float value) { (void)id; (void)value; return true; }
bool driver_motor_set_speed(driver_motor_id_t id, float value) { (void)id; (void)value; return true; }
bool driver_servo_set_angle(float angle) { (void)angle; return true; }
#include "motor_brake_fake.h"
static void command(const char *text) {
    assert(strlen(text) < sizeof(input)); strcpy(input, text); available = strlen(text);
    for (unsigned i = 0; i < 256U; ++i) app_debug_process();
}
static void setup(void) {
    used = available = 0U; output[0] = 0; now = 100U;
    stopped = prepared = auto_stop_ack = true; busy = tx_busy = fail_clear = false;
    queued_uart=false;uart_pending=0;
    assert(app_debug_init()); assert(app_capture_init()); app_control_init();
    driver_imu_data = (driver_imu_data_t){.valid = true, .timestamp_ms = now, .roll_rad = 0.02f};
    driver_motor_feedback[0] = (driver_motor_feedback_t){.valid = true, .timestamp_ms = now};
    driver_motor_protocol_feedback[0].status = 0x40U;
    driver_motor_feedback[0].fault = false;
}

static void test_dynamic(void) {
    const app_balance_tuning_t t={
        .loop={{.kp=.000035f,.output_limit=.05236f},{.kp=12.24f,.output_limit=.5f},{.kp=8.5f,.output_limit=1.6f}},
        .roll_reference_limit_rad=.05236f
    };
    for (unsigned profile=17;profile<=21;profile+=4)
    for (unsigned mode=1;mode<=2;++mode) {
        setup(); app_balance_configure(&t);
        command("balance dynamic on\n"); assert(app_balance_dynamic_mode()==0);
        assert(strstr(output,"LP8_ON_REQUIRED"));
        command("rate filter on\n");
        command(mode==1 ? "balance dynamic shadow\n" : "balance dynamic on\n");
        assert(app_balance_dynamic_mode()==mode);
        command("rate filter off\n"); assert(app_balance_rate_filter_mode()==2);
        command(profile==17 ? "ident configure 17\n" : "ident configure 21\n");
        used=0; output[0]=0;
        command("@9001 ident record\n");
        assert(app_capture_binary_schema()==4 && app_capture_binary_frame_bytes()==128);
        command("balance dynamic off\n"); assert(app_balance_dynamic_mode()==mode);
        assert(app_control_request_balance(true)==APP_REQUEST_OK);
        for (unsigned n=0;n<400;++n) {
            now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            driver_imu_data.roll_rad=.0005f;
            driver_imu_data.roll_rate_rad_s=.01f*sinf((float)n*.02f);
            driver_motor_protocol_feedback[0].status=0xE7U;
            app_capture_control_begin(); app_control_tick(); app_capture_control_end();
            for (unsigned i=0;i<12;++i) app_debug_process();
            if (app_balance_debug.valid) {
                assert(app_balance_debug.dynamic_flags & APP_DYNAMIC_VALID);
                const float expected= mode==1 ? app_balance_debug.nominal_raw_nm : app_balance_debug.dynamic_shadow_nm;
                assert(fabsf(app_control_torque_nm-expected)<1e-7f);
            }
        }
        assert(app_control_mode==APP_CONTROL_BALANCE);
        command("capture stop\n");
        assert(app_capture_status().state==APP_CAPTURE_DONE);
        const char *name=profile==17 ? (mode==1 ? "build/dynamic_shadow.bin" : "build/dynamic_on.bin") :
            (mode==1 ? "build/dynamic_shadow_p21.bin" : "build/dynamic_on_p21.bin");
        FILE *file=fopen(name,"wb");
        assert(file); assert(fwrite(output,1,used,file)==used); fclose(file);
        command("balance dynamic off\n"); assert(app_balance_dynamic_mode()==mode);
        /* The identification BASE guard sees the complete dynamic torque. */
        if (mode==2) {
            assert(app_identify_configure((uint8_t)profile)); app_identify_recording(true);
            assert(app_identify_start(99,now));
            driver_imu_data.roll_rad=.009f; driver_imu_data.roll_rate_rad_s=0;
            app_control_tick();
            assert(app_control_torque_nm>.8f);
            assert(app_identify_snapshot().reason==IDENT_TORQUE);
            assert(app_identify_snapshot().applied_nm==0);
        }
        driver_imu_data.roll_rad=.3f; app_control_tick();
        assert(app_control_mode==APP_CONTROL_FAULT && app_control_torque_nm==0);
        assert(!app_balance_debug.dynamic_flags);
        command("balance stop\nfault clear\n"); app_control_tick();
        command("balance dynamic off\n"); assert(app_balance_dynamic_mode()==0);
        command("balance dynamic on\n"); assert(app_balance_dynamic_mode()==2);
        app_balance_tuning_t invalid=t; invalid.loop[1].ki=.001f; app_balance_configure(&invalid);
        assert(app_control_request_balance(true)==APP_REQUEST_DYNAMIC_CONFIG);
        assert(mask==0);
    }
}

int main(void) {
    (void)test_dynamic; /* v1 fixed-dynamic assertions superseded by test_refactor_kernel. */
    setup();
    /* Exercise the real console/control path with filtering active: the raw
     * roll fall check must still stop the motor and clear filter validity. */
    command("rate filter on\n");
    assert(app_balance_rate_filter_mode() == 2U);
    app_balance_tuning_t t = *app_balance_current_tuning();
    t.loop[1].kp = 1.0f; t.loop[2].kp = 1.0f; app_balance_configure(&t);
    command("@1 balance start\n"); assert(app_control_balance_requested());
    app_control_tick(); app_control_tick(); app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE && app_control_torque_nm > 0.019f);
    assert(app_balance_debug.rate_filter_valid);
    command("status\n"); assert(strstr(output, "id=1 result=accepted"));
    driver_imu_data.roll_rad = 0.3f;
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT && app_control_torque_nm == 0.0f);
    assert(!app_balance_debug.valid);
    assert(!app_balance_debug.rate_filter_valid);
    command("balance stop\n");
    command("fault clear\n");
    command("log clear\nfault show\n");
    assert(strstr(output, "source=control cause=0x10"));
    assert(strstr(output, "mode=BALANCE faults=0x00000000"));
    assert(strstr(output, "torque_nm=0.02"));
    assert(strstr(output, "result=accepted operation=fault.clear"));
    assert(mask == 0U);

    /* With TX blocked and no main-loop polling, real state transitions remain
     * in history in occurrence order. No later state is inferred as a reply. */
    setup(); tx_busy = true;
    command("@31 balance start\n");
    for (unsigned i = 0; i < 12U; ++i) command("info\n");
    app_control_tick(); app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);
    driver_imu_data.roll_rad = 0.3f; ++now; app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT);
    now += 5000U; tx_busy = false; command("\n"); command("log show\n");
    assert(strstr(output, "id=31 result=accepted operation=balance.start"));
    char *started = strstr(output, "from=ARMING to=BALANCE");
    char *failed = strstr(output, "from=BALANCE to=FAULT");
    assert(started && failed && started < failed);
    assert(!strstr(output, "result=done") && !strstr(output, "result=timeout"));

    setup(); tx_busy = true; command("@32 motor init\n");
    assert(app_control_mode == APP_CONTROL_PREPARING);
    busy = false; app_control_tick();
    driver_motor_feedback[0].fault = true; app_control_tick();
    tx_busy = false; command("log show\n");
    assert(strstr(output, "from=PREPARING to=STOP"));
    assert(strstr(output, "from=STOP to=FAULT"));

    /* The direct control API cancels preparation without UI/console metadata. */
    setup(); tx_busy = true; command("@33 motor init\n");
    assert(app_control_request_balance(false) == APP_REQUEST_OK); app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP);
    tx_busy = false; command("log show\n");
    assert(!strstr(output, "source=ui")); /* No fabricated button event. */
    assert(strstr(output, "source=console operation=motor.init result=OK"));
    assert(strstr(output, "from=PREPARING to=STOP"));

    /* Repeated STOP is idempotent. The console never claims physical output
     * has stopped before the driver receives fresh output-off feedback. */
    setup(); command("balance start\n"); app_control_tick(); app_control_tick();
    used = 0U; output[0] = 0; auto_stop_ack = false;
    command("@34 balance stop\n"); app_control_tick();
    command("@35 balance stop\nstatus\n");
    assert(app_control_mode == APP_CONTROL_STOP && !driver_motor_stopped());
    assert(strstr(output, "id=34 result=accepted operation=balance.stop"));
    assert(strstr(output, "id=35 result=accepted operation=balance.stop"));
    assert(strstr(output, "stopped=0"));
    stopped = true; command("status\n"); assert(strstr(output, "stopped=1"));
    assert(!strstr(output, "result=done"));

    /* UI/console share admission and rely on ARMING for the final guard. */
    setup(); prepared = false;
    assert(app_control_request_balance(true) != APP_REQUEST_OK);
    command("balance start\ncheck\n");
    assert(strstr(output, "code=MOTOR_NOT_PREPARED"));
    assert(strstr(output, "request=MOTOR_NOT_PREPARED"));
    setup(); driver_imu_data.roll_rad = 0.3f; command("check\n");
    assert(strstr(output, "ready=0 request=OK") && strstr(output, "angle=FAIL"));
    command("@36 balance start\n"); app_control_tick(); app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT && !driver_motor_feedback[0].enabled);
    command("log show\n");
    assert(strstr(output, "id=36 result=accepted") && strstr(output, "from=ARMING to=FAULT"));
    setup(); command("balance start\n"); command("fault clear\n");
    assert(strstr(output, "code=RUN_REQUEST_ACTIVE operation=fault.clear"));
    setup(); fail_clear = true; command("fault clear\n");
    assert(strstr(output, "code=DRIVER_REJECTED operation=fault.clear"));
    setup(); command("rear status\n");
    assert(strstr(output, "rear=1 prepared=") && strstr(output, "result=ok"));
    command("rear init\n");
    assert(app_control_mode == APP_CONTROL_REAR_TEST && strstr(output, "accepted=1"));
    command("rear torque 0.01 250\n");
    assert(strstr(output, "code=REAR_NOT_RUNNING"));
    command("rear stop\n");
    assert(app_control_mode == APP_CONTROL_STOP && strstr(output, "accepted=1"));
    assert(mask == 0U);
    puts("Admission-only console, congestion, ordered events, UI cancellation and fault snapshot passed");
    return 0;
}
