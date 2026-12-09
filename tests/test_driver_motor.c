#define TEST_TRACK_PRIMASK
#define TEST_REAL_DRIVER
#include "debug_hooks_fake.h"
/* Real normal-mode driver, HAL boundary simulation. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if APP_BALANCE_LATENCY
static struct { uint32_t CYCCNT; } latency_clock;
#define DWT (&latency_clock)
#endif
#include "../User/driver_motor.c"
#if APP_BALANCE_LATENCY
static FDCAN_TxEventFifoTypeDef event;
HAL_StatusTypeDef HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *h, FDCAN_TxEventFifoTypeDef *out) {
    assert(h->Instance->TXEFS == 1);
    *out = event; h->Instance->TXEFS = 0; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigTimestampCounter(FDCAN_HandleTypeDef *h, uint32_t p)
{ (void)h; assert(p == FDCAN_TIMESTAMP_PRESC_1); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTimestampCounter(FDCAN_HandleTypeDef *h, uint32_t p)
{ (void)h; assert(p == FDCAN_TIMESTAMP_INTERNAL); return HAL_OK; }
#endif
static FDCAN_GlobalTypeDef regs;
uint32_t test_irq_mask;
FDCAN_HandleTypeDef hfdcan1 = {.Instance = &regs};
static uint32_t now, pending, last_id, drives, setups, stops;
static uint32_t latest_request=1U, node_drives[2];
static uint16_t node_sequence[2];
static uint8_t sent[8], wire[8], tag;
static int32_t sample_iq_ma, sample_vq_mv;
static uint16_t sample_vbus_mv;
static FDCAN_RxHeaderTypeDef rx_header;
static bool rx_available, complete_tx = true;
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{ (void)h; assert((f->FilterID1 == 0x281 && f->FilterID2 == 0x283) ||
                  (f->FilterID1 == 0x291 && f->FilterID2 == 0x294)); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d)
{ (void)h;(void)a;(void)b;(void)c;(void)d;return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b)
{ (void)h;(void)a;(void)b;return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h;return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { (void)h;assert(!"Blocking CAN stop must not be used for recovery");return HAL_ERROR; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) {
    unsigned slot=0; while(slot<3 && (pending&(1U<<slot))) ++slot;
    h->Instance->TXFQS=slot<<16;
    return 3U-((pending&1U)!=0)-((pending&2U)!=0)-((pending&4U)!=0);
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,const FDCAN_TxHeaderTypeDef *f,const uint8_t *p) {
    assert(pending!=7U); assert(f->IdType==FDCAN_STANDARD_ID && f->FDFormat==FDCAN_CLASSIC_CAN && f->BitRateSwitch==FDCAN_BRS_OFF);
#if APP_BALANCE_LATENCY
    if (f->TxEventFifoControl == FDCAN_STORE_TX_EVENTS) {
        assert(f->Identifier == 0x203 && !h->Instance->TXEFS);
        event = (FDCAN_TxEventFifoTypeDef){f->MessageMarker, f->Identifier,
                (uint16_t)(h->Instance->TSCV + 17), FDCAN_TX_EVENT};
        h->Instance->TXEFS = 1;
    }
#endif
    last_id=f->Identifier; memset(sent,0,8);
    if (last_id==0x203 || last_id==0x202 || last_id==0x213 || last_id==0x214 || last_id==0x212) { assert(f->DataLength==8);memcpy(sent,p,8); }
    else assert(f->DataLength==0);
#ifdef TEST_CAN_TX_OBSERVER
    TEST_CAN_TX_OBSERVER(now,last_id,sent,f->DataLength);
#endif
    if(last_id==0x202 || last_id==0x212) assert(sent[1] == (sent[0]==0x70 ? 1U : 5U));
    if(last_id==0x203 || last_id==0x213 || last_id==0x214) ++drives; else if(last_id==0x202 || last_id==0x212) ++setups; else ++stops;
    if(last_id==0x203 || last_id==0x213 || last_id==0x214) {
        unsigned node=last_id!=0x203; ++node_drives[node]; node_sequence[node]=get16(sent+6);
    }
    latest_request=1U; while(pending&latest_request) latest_request<<=1;
    h->Instance->TXBTO &= ~latest_request;
    if(complete_tx) h->Instance->TXBTO |= latest_request;
    else pending |= latest_request;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h) { (void)h;return latest_request; }
uint32_t HAL_FDCAN_IsTxBufferMessagePending(const FDCAN_HandleTypeDef *h,uint32_t m) { (void)h;return pending&m; }
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h,uint32_t m) { (void)h;pending &= ~m;return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h,uint32_t f) { (void)h;(void)f;return rx_available; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t f,FDCAN_RxHeaderTypeDef *r,uint8_t *p)
{ (void)h;(void)f;*r=rx_header;memcpy(p,wire,8);rx_available=false;return HAL_OK; }
static void put16(uint8_t *p,uint16_t v) {p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void report_node(unsigned node, uint16_t flags, uint8_t op, uint8_t result,
                        uint16_t seq, uint16_t ack, int32_t rpm) {
    uint32_t base = WHEEL_FAST + WHEEL_NODE_STRIDE * node;
    rx_header = (FDCAN_RxHeaderTypeDef){base+1, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8,
                                      FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN};
    wheel_operation(wire, op, result, 0, seq, node ? MOTOR_REAR_ILIMIT_MA : MOTOR_RUN_ILIMIT_MA);
    rx_available = true; driver_motor_rx(1);
    rx_header.Identifier = base+2;
    wheel_put_signed(wire, sample_vq_mv); wheel_put16(wire+2, sample_vbus_mv);
    rx_available = true; driver_motor_rx(1);
    rx_header.Identifier = base;
    wheel_fast(wire, sample_iq_ma, rpm, ack, flags);
    rx_available = true; driver_motor_rx(1);
}
static void report(uint16_t flags, uint8_t op, uint8_t result, uint16_t seq, uint16_t ack, int32_t rpm) {
    report_node(0, flags, op, result, seq, ack, rpm);
}
static void tick(void) {now+=2;driver_motor_tick();}
static void reset(void) {
    now=100;pending=last_id=drives=setups=stops=tag=0;complete_tx=true;regs=(FDCAN_GlobalTypeDef){0};
    sample_iq_ma = sample_vq_mv = 0;
    sample_vbus_mv = 48000U;
    const driver_motor_config_t cfg[2]={{0x203,0x281},{0,0}};
    assert(driver_motor_init(cfg));tick();assert(last_id==SETUP_ID && sent[0]==QUERY);
}
static void reset_dual(void) {
    now=100; pending=last_id=drives=setups=stops=tag=0; complete_tx=true; regs=(FDCAN_GlobalTypeDef){0};
    const driver_motor_config_t cfg[2]={{0x203,0x281},{0x213,0x291}};
    assert(driver_motor_init(cfg)); tick(); assert(setups==2U);
    tick(); assert(last_id==0x212U);
    report_node(0,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    assert(driver_motor_stopped_for(DRIVER_MOTOR_REACTION_WHEEL));
    assert(driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL));
}
static void idle(uint16_t flags) { report(flags,QUERY,0,9,0,0);tick();assert(driver_motor_stopped()); }
static void arm(void) {
    assert(driver_motor_enable(0,true));tick();assert(sent[0]==QUERY);
    report(ALIGNED|SPEED,INIT,OK,10,0,0);tick();assert(last_id==SETUP_ID && sent[0]==ARM && get16(sent+2)==11);
    assert(sent[1] == 5U && get32(sent+4)==MOTOR_RUN_ILIMIT_MA);
    report(SESSION|ALIGNED|SPEED,ARM,OK,11,65535,0);tick();
    assert(last_id==COMMAND_ID && get16(sent)==0 && !driver_motor_feedback[0].enabled);
}
static void running(void) {
    reset();idle(ALIGNED|SPEED);arm();
    report(0xE7,ARM,OK,11,get16(sent+6),0);tick();assert(driver_motor_feedback[0].enabled);
}
static void dual_rate_test(bool speed) {
    reset_dual();
    uint8_t rear_op=speed ? ARM_SPEED : ARM;
    assert(driver_motor_enable(0,true));
    assert(speed ? driver_motor_set_speed(1,30) : driver_motor_enable(1,true)); tick();
    for(unsigned n=0;n<2;++n) report_node(n,ALIGNED|SPEED,QUERY,0,9,0,0);
    tick();
    for(unsigned n=0;n<2;++n) report_node(n,SESSION|ALIGNED|SPEED,n ? rear_op : ARM,OK,10,0,0);
    tick();
    for(unsigned n=0;n<2;++n) report_node(n,0xE7,n ? rear_op : ARM,OK,10,node_sequence[n],0);
    tick(); assert(driver_motor_feedback[0].enabled && driver_motor_feedback[1].enabled);
    uint32_t fly_start=node_drives[0], rear_start=node_drives[1];
    complete_tx=false;
    assert(driver_motor_trace_request(0xfffe,0)); /* Active diagnostic retries alongside both control rates. */
    for(unsigned i=0;i<100;++i) {
        regs.TXBTO |= pending; pending=0;
        report_node(0,0xE7,ARM,OK,10,node_sequence[0],0);
        if(i%10==0) report_node(1,0xE7,rear_op,OK,10,node_sequence[1],0);
        tick();
        assert(driver_motor_feedback[0].enabled && driver_motor_feedback[1].enabled);
        assert(!(motors[0].tx_mask & motors[1].tx_mask));
    }
    assert(node_drives[0]-fly_start==100 && node_drives[1]-rear_start==10);
    /* Rear stop remains urgent even between rear 20 ms target slots. */
    regs.TXBTO |= pending; pending=0;
    assert(driver_motor_enable(1,false));
    report_node(0,0xE7,ARM,OK,10,node_sequence[0],0); tick();
    assert(last_id==0x091 && driver_motor_feedback[0].enabled);
    regs.TXBTO |= pending; pending=0; tick();
    report_node(0,0xE7,ARM,OK,10,node_sequence[0],0);
    report_node(1,ALIGNED|SPEED,rear_op,OK,10,node_sequence[1],0); tick();
    assert(driver_motor_stopped_for(1) && driver_motor_feedback[0].enabled);
    complete_tx=true;
}
static void rear_watchdog_test(bool speed) {
    reset_dual(); uint8_t op=speed ? ARM_SPEED : ARM;
    assert(speed ? driver_motor_set_speed(1,30) : driver_motor_enable(1,true)); tick();
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    report_node(1,SESSION|ALIGNED|SPEED,op,OK,10,0,0); tick();
    report_node(1,0xE7,op,OK,10,node_sequence[1],0); tick();
    uint16_t frozen=node_sequence[1];
    /* Advancing heartbeat timestamps alone must not defeat the ACK watchdog. */
    for(unsigned i=0;i<40 && !driver_motor_feedback[1].fault;++i) {
        report_node(1,0xE7,op,OK,10,frozen,0); tick();
    }
    assert(driver_motor_feedback[1].fault);
    assert(rear_diag.first_stop.reason==MOTOR_STOP_ACK_TIMEOUT);
    assert(!driver_motor_feedback[0].fault);
}
static void rear_speed_protocol_test(void) {
    reset_dual();
    assert(!driver_motor_set_speed(0,30));
    assert(!driver_motor_set_speed(1,NAN));
    assert(!driver_motor_set_speed(1,MOTOR_REAR_SPEED_LIMIT_RPM));
    assert(!driver_motor_set_speed(1,-MOTOR_REAR_SPEED_LIMIT_RPM));
    assert(driver_motor_set_speed(1,12.3f)); tick();
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    assert(last_id==0x212 && sent[0]==ARM_SPEED && get32(sent+4)==MOTOR_REAR_ILIMIT_MA);
    report_node(1,SESSION|ALIGNED|SPEED,ARM_SPEED,OK,10,0,0); tick();
    assert(last_id==0x214 && wheel_i16(sent)==123*MOTOR_REAR_SIGN && get16(sent+4)==motors[1].setup_sequence);
    report_node(1,0xE7,ARM_SPEED,OK,10,node_sequence[1],0); tick();
    assert(driver_motor_feedback[1].enabled);
    uint32_t setup_count=setups;
    assert(driver_motor_set_speed(1,-25.5f));
    for(unsigned i=0;i<10;++i) {
        report_node(1,0xE7,ARM_SPEED,OK,10,node_sequence[1],0); tick();
    }
    assert(setups==setup_count && last_id==0x214 && wheel_i16(sent)==-255*MOTOR_REAR_SIGN);
    assert(!driver_motor_set_torque(1,.02f) && !driver_motor_enable(1,true));
    assert(driver_motor_set_speed(1,0));
    for(unsigned i=0;i<10;++i) {
        report_node(1,0xE7,ARM_SPEED,OK,10,node_sequence[1],0); tick();
    }
    assert(driver_motor_feedback[1].enabled && wheel_i16(sent)==0 && rear_diag.speed_mode);
    /* A different session/mode in feedback must fail closed. */
    report_node(1,0xE7,ARM,OK,10,node_sequence[1],0); tick();
    assert(driver_motor_feedback[1].fault && rear_diag.first_stop.speed_mode);
    assert(rear_diag.first_stop.speed_cmd_rpm_x10==0);

    reset_dual(); assert(driver_motor_enable(1,true));
    assert(!driver_motor_set_speed(1,30)); /* No implicit current-to-speed switch. */

    reset_dual(); assert(driver_motor_set_speed(1,30)); tick();
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    /* An old FOC never echoes ARM_SPEED. No fallback to torque is allowed. */
    for(unsigned i=0;i<600 && !driver_motor_feedback[1].fault;++i) {
        report_node(1,ALIGNED|SPEED,ARM,OK,10,0,0); tick();
    }
    assert(driver_motor_feedback[1].fault && !driver_motor_feedback[1].enabled && drives==0);
}

static void trace_reply(uint16_t token,uint16_t word,uint32_t value) {
    rx_header=(FDCAN_RxHeaderTypeDef){0x294,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,8,FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN};
    put16(wire,token); put16(wire+2,word);
    for(unsigned i=0;i<4;++i) wire[4+i]=(uint8_t)(value>>(8*i));
    rx_available=true; driver_motor_rx(1);
}
static void trace_tests(void) {
    uint32_t value;
    reset_dual();
    uint32_t cadence=motors[1].last_send_ms, drives_before=drives, stops_before=stops;
    assert(driver_motor_trace_request(0xfffe,0)); assert(!driver_motor_trace_request(0xfffe,0));
    tick(); assert(last_id==0x212 && sent[0]==0x70 && sent[1]==1);
    uint16_t token=get16(sent+2);
    assert(motors[1].last_send_ms==cadence && drives==drives_before && stops==stops_before);
    trace_reply(token+1,0xfffe,7); assert(driver_motor_trace_poll(&value)==1);
    trace_reply(token,3,7); assert(driver_motor_trace_poll(&value)==1);
    now+=30; tick(); assert(get16(sent+2)==token); /* exact retry */
    trace_reply(token,0xfffe,0x12342800); assert(driver_motor_trace_poll(&value)==2 && value==0x12342800);
    driver_motor_trace_cancel(); trace_reply(token,0xfffe,0); assert(driver_motor_trace_poll(&value)==0);
    /* Diagnostic completion cannot satisfy a pending STOP acknowledgement. */
    assert(driver_motor_trace_request(0xfffe,0)); complete_tx=false; tick();
    assert(motors[1].diagnostic_tx); begin_stop(&motors[1],false,now);
    assert(!motors[1].stop_acked); complete_tx=true; tick(); assert(!motors[1].stop_acked);
    tick(); assert(motors[1].stop_acked); /* actual STOP completed */
    reset_dual(); assert(driver_motor_trace_request(0xfffe,0)); tick();
    now+=251; tick(); assert(driver_motor_trace_poll(&value)==3 && value==8);
    assert(!motors[1].fault_latched); /* unsupported/old firmware is diagnostic-only */
    reset_dual(); assert(driver_motor_trace_request(0,3)); motors[1].setup_state=SETUP_STREAM;
    trace_tick(now); assert(driver_motor_trace_poll(&value)==3 && value==3);
    reset_dual(); assert(driver_motor_trace_request(0xfffe,0)); complete_tx=false; tick();
    now+=5; reap_tx(&motors[1],now); assert(!motors[1].fault_latched);
    reap_tx(&motors[1],now); assert(!motors[1].tx_mask && !motors[1].diagnostic_tx);
    reset_dual(); assert(driver_motor_trace_request(0xfffe,0)); tick();
    trace_reply(get16(sent+2),0xfffd,4); assert(driver_motor_trace_poll(&value)==3 && value==4);
    reset_dual(); assert(driver_motor_trace_request(0xfffc,3));
    motors[1].setup_state=SETUP_STREAM; trace_tick(now);
    assert(driver_motor_trace_poll(&value)==1 && get16(sent+4)==0xfffc);
    driver_motor_trace_cancel();
    puts("trace transport retry/correlation/STOP priority/timeout PASS");
}
static void brake_report(int32_t rpm_x10) {
    report(0xE7, ARM, OK, 11, node_sequence[0], rpm_x10); tick();
}
static void brake_release_tests(void) {
    /* Exercise the actual CAN encoder and decoded raw-axis feedback, for both
     * operator and automatic stops. Installation sign must not change this. */
    for (int automatic = 0; automatic <= 1; ++automatic)
        for (int sign = -1; sign <= 1; sign += 2) {
            running();
            assert(driver_motor_set_torque(0, sign * MOTOR_REACTION_SIGN * .9f * MOTOR_TORQUE_LIMIT_NM));
            sample_iq_ma = sign * 45000;
            brake_report(sign * 20000);
            assert((int16_t)get16(sent) * sign > 0);
            assert(get16(sent + 2) * 10U == MOTOR_IQ_SLEW_MA_S);
            unsigned before_setups = setups, before_stops = stops;
            uint16_t session = motors[0].setup_sequence;
            int32_t rpm = sign * (automatic ? 30002 : 20000);
            if (!automatic) assert(driver_motor_brake());
            const int32_t currents[] = {45000, 12000, 2, 0, -2, -12000, -25000};
            for (unsigned n = 0; n < sizeof currents / sizeof currents[0]; ++n) {
                sample_iq_ma = sign * currents[n];
                brake_report(rpm);
                assert(last_id == COMMAND_ID && motors[0].braking);
                assert(motors[0].overspeed_braking == (bool)automatic);
                assert((int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 2);
                assert(get16(sent + 2) * 10U == (currents[n] > 0 ? 250000U : 50000U));
                assert(setups == before_setups && stops == before_stops);
                assert(motors[0].setup_sequence == session);
            }
            /* If rotation reverses, retire current that now drives that motion. */
            brake_report(-sign * 1000);
            assert(get16(sent + 2) * 10U == 250000U);
            assert((int16_t)get16(sent) * sign > 0);
            assert(abs((int)(int16_t)get16(sent) * 2) < (int)MOTOR_BRAKE_ILIMIT_MA);
            /* Zero RPM must not select the fast release rate or a nonzero target. */
            brake_report(0);
            assert(get16(sent) == 0 && get16(sent + 2) * 10U == 50000U);
            sample_iq_ma = sign * 20000;
            brake_report(rpm);
            assert(get16(sent + 2) * 10U == 250000U);
            for (unsigned n = 0; n < 30; ++n) tick();
            assert(!motors[0].braking && driver_motor_feedback[0].fault);
        }
    puts("Brake ramp: +/-45 A motoring release at 250 A/s, buildup at 50 A/s, taper and stale feedback PASS");
}
static void brake_tests(void) {
    running();
    assert(driver_motor_set_torque(0, .1f)); brake_report(1000);
    assert(get16(sent + 2) * 10U == MOTOR_IQ_SLEW_MA_S);
    for (int sign = -1; sign <= 1; sign += 2) {
        running(); brake_report(sign * (int32_t)(WHEEL_TRIP_SPEED_RPM * 10 - 1));
        assert(!driver_motor_feedback[0].fault);
        assert(driver_motor_brake());
        assert(!driver_motor_enable(0, true));
        brake_report(sign * (int32_t)(WHEEL_TRIP_SPEED_RPM * 5));
        assert(last_id == COMMAND_ID && (int16_t)get16(sent) * sign < 0);
        assert(abs((int)(int16_t)get16(sent) * 2) == (int)MOTOR_BRAKE_ILIMIT_MA);
        assert(get16(sent + 2) * 10U == MOTOR_BRAKE_IQ_SLEW_MA_S);
        assert(driver_motor_busy() && !driver_motor_stopped());
        assert(driver_motor_set_torque(0, sign * MOTOR_TORQUE_LIMIT_NM));
        brake_report(sign * (int32_t)(MOTOR_BRAKE_TAPER_RPM * 5));
        assert((int16_t)get16(sent) * sign < 0); /* Balance targets cannot override braking. */
        assert(abs((int)(int16_t)get16(sent) * 2) == (int)MOTOR_BRAKE_ILIMIT_MA / 2);
        brake_report(-sign * 50); /* If feedback crosses zero, current follows its new sign. */
        assert((int16_t)get16(sent) * sign > 0);
        for (unsigned n = 0; n < MOTOR_BRAKE_SETTLE_MS / 2 + 2; ++n) brake_report(0);
        assert(!motors[0].braking && motors[0].setup_state == SETUP_STOPPING);
        assert(!driver_motor_stopped()); tick();
        report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 0); tick();
        assert(driver_motor_stopped() && !driver_motor_feedback[0].fault);

        running(); brake_report(sign * (int32_t)(WHEEL_TRIP_SPEED_RPM * 10));
        assert(driver_motor_feedback[0].fault);
        assert(driver_motor_diag.first_stop.reason == MOTOR_STOP_OVERSPEED);
    }
    running(); brake_report(20000); assert(driver_motor_brake());
    uint32_t began = now;
    while (!driver_motor_feedback[0].fault) {
        assert(driver_motor_brake()); brake_report(20000);
    }
    assert(now - began == MOTOR_BRAKE_TIMEOUT_MS);
    assert(driver_motor_diag.first_stop.reason == MOTOR_STOP_BRAKE_TIMEOUT);

    running(); brake_report(20000); assert(driver_motor_brake());
    uint16_t frozen = node_sequence[0];
    for (unsigned n = 0; n < MOTOR_ACK_TIMEOUT_MS && !driver_motor_feedback[0].fault; ++n) {
        report(0xE7, ARM, OK, 11, frozen, 20000); tick();
    }
    assert(driver_motor_diag.first_stop.reason == MOTOR_STOP_ACK_TIMEOUT);
    assert(!motors[0].braking);

    running(); brake_report(20000); assert(driver_motor_brake());
    for (unsigned n = 0; n < 30 && !driver_motor_feedback[0].fault; ++n) tick();
    assert(driver_motor_feedback[0].fault && !motors[0].braking);
    running(); brake_report(20000); assert(driver_motor_brake());
    assert(driver_motor_estop()); tick();
    assert(!motors[0].braking && driver_motor_feedback[0].fault);
    running(); brake_report(20000); assert(driver_motor_brake());
    assert(driver_motor_enable(0, false)); tick();
    assert(!motors[0].braking && last_id == STOP_ID);
    reset(); idle(ALIGNED | SPEED);
    report(ALIGNED | SPEED, QUERY, 0, 9, 0, 20000); tick();
    unsigned before = drives;
    assert(driver_motor_brake()); tick();
    assert(drives == before && driver_motor_stopped()); /* Never re-arm a coasting motor. */
    puts("Flywheel braking: signs, taper, settle, deadlines, faults and configured trip PASS");
}
static void overspeed_recovery_tests(void) {
    for (unsigned driver_trip = 0; driver_trip < 2; ++driver_trip) {
        running();
        if (driver_trip) {
            brake_report((int32_t)(WHEEL_TRIP_SPEED_RPM * 10));
            assert(driver_motor_diag.first_stop.reason == MOTOR_STOP_OVERSPEED);
            assert(driver_motor_enable(0, false)); tick();
        } else {
            /* Application detects its configurable speed limit first. */
            assert(driver_motor_enable(0, false)); tick();
        }
        assert(last_id == STOP_ID); /* ESTOP would invalidate the real FOC alignment. */
        tick(); report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 5000); tick();
        assert(driver_motor_stopped());
        unsigned before = setups;
        assert(!driver_motor_clear_fault()); /* Still spinning: no destructive remote CLEAR. */
        assert(setups == before);
        report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 0); tick();
        assert(driver_motor_clear_fault());
        assert(setups == before && driver_motor_prepared());
        assert(!driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled);
        assert(driver_motor_enable(0, true)); tick();
        report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 0); tick();
        assert(last_id == SETUP_ID && sent[0] == ARM); /* No CLEAR or INIT. */
    }
    running(); brake_report((int32_t)(WHEEL_TRIP_SPEED_RPM * 10)); tick();
    report(SPEED | 0x0808, ARM, OK, 11, node_sequence[0], 0); tick();
    tick(); report(SPEED | 0x0808, ARM, OK, 11, node_sequence[0], 0); tick();
    assert(!motors[0].overspeed_stop && driver_motor_clear_fault());
    for (unsigned n = 0; n < 8 && !(last_id == SETUP_ID && sent[0] == CLEAR); ++n) {
        report(SPEED | 0x0808, ARM, OK, 11, node_sequence[0], 0); tick();
    }
    assert(last_id == SETUP_ID && sent[0] == CLEAR); /* Genuine FOC fault still clears remotely. */

    running(); brake_report((int32_t)(WHEEL_TRIP_SPEED_RPM * 10));
    for (unsigned n = 0; n <= MOTOR_STOP_TIMEOUT_MS / 2 + 12; ++n) tick();
    assert(!motors[0].overspeed_stop && last_id == motors[0].estop_id);
    puts("Host overspeed: STOP/low-speed recovery/ARM without INIT; FOC faults and failed STOP escalate PASS");
}
static void stopped_rejection_recovery_tests(void) {
    for (unsigned driver_trip = 0; driver_trip < 2; ++driver_trip) {
        running();
        if (driver_trip) {
            brake_report((int32_t)(WHEEL_TRIP_SPEED_RPM * 10));
            assert(driver_motor_enable(0, false)); tick();
        } else { assert(driver_motor_enable(0, false)); tick(); }
        tick();
        /* Real FOC prioritizes STOP, then rejects a queued old torque frame.
         * REJECTED remains set until the next ARM; alignment is still valid. */
        uint16_t stopped_status = ALIGNED | SPEED | SEQUENCE | REJECTED;
        report(stopped_status, ARM, OK, 11, node_sequence[0], 0); tick();
        assert(driver_motor_stopped());
        unsigned before = setups;
        assert(driver_motor_clear_fault());
        assert(driver_motor_prepared() && motors[0].goal != CLEAR);
        assert(setups == before && !driver_motor_feedback[0].enabled);
        assert(driver_motor_enable(0, true)); tick();
        report(stopped_status, ARM, OK, 11, node_sequence[0], 0); tick();
        assert(last_id == SETUP_ID && sent[0] == ARM);
    }
    running(); brake_report((int32_t)(WHEEL_TRIP_SPEED_RPM * 10));
    assert(driver_motor_enable(0, false)); tick(); tick();
    report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 0); tick();
    assert(driver_motor_stopped());
    now += MOTOR_TIMEOUT_MS + 1;
    unsigned before = setups;
    assert(!driver_motor_clear_fault()); /* Stale feedback cannot authorize remote CLEAR. */
    assert(motors[0].goal != CLEAR && setups == before);
    report(ALIGNED, ARM, OK, 11, node_sequence[0], 0); tick();
    assert(!driver_motor_clear_fault()); /* Speed unknown: wait, retaining calibration. */
    assert(motors[0].goal != CLEAR);
    report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 0); tick();
    assert(driver_motor_clear_fault() && driver_motor_prepared());
    puts("Stopped rejected commands and stale/invalid speed preserve calibration PASS");
}
static void recovery_report(int32_t rpm_x10) {
    report(0xE7, ARM, OK, motors[0].setup_sequence, node_sequence[0], rpm_x10); tick();
}
static void recovery_start(int sign) {
    running();
    unsigned before_setups = setups, before_stops = stops;
    uint16_t sequence = motors[0].setup_sequence;
    brake_report(sign * (int32_t)(motors[0].trip_rpm * 10 + 2));
    assert(motors[0].overspeed_braking && !driver_motor_enable(0, true));
    assert(!driver_motor_clear_fault());
    assert(last_id == COMMAND_ID);
    assert((int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 2);
    assert(get16(sent + 2) * 10U == MOTOR_BRAKE_IQ_SLEW_MA_S);
    assert(motors[0].setup_sequence == sequence && setups == before_setups && stops == before_stops);
    assert(driver_motor_busy() && driver_motor_feedback[0].fault);
}
static void post_overspeed_brake_tests(void) {
    /* Real configured boundary, including CAN v5 speeds above int16/10 range. */
    for (int sign = -1; sign <= 1; sign += 2) {
        running();
        unsigned before_setups = setups, before_stops = stops;
        brake_report(sign * 29999);
        assert(!motors[0].braking && !driver_motor_feedback[0].fault);
        const int32_t speeds[] = {30000, 30002, 35000, 39999};
        for (unsigned n = 0; n < sizeof speeds / sizeof speeds[0]; ++n) {
            brake_report(sign * speeds[n]);
            assert(motors[0].overspeed_braking && last_id == COMMAND_ID);
            assert(motors[0].peer.rpm_x10 == sign * speeds[n]);
            assert((int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 2);
            assert(setups == before_setups && stops == before_stops);
        }
        brake_report(sign * 40000);
        assert(!motors[0].braking && last_id == motors[0].estop_id);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        recovery_start(sign);
        uint32_t began = motors[0].brake_started_ms;
        unsigned before_setups = setups, before_stops = stops;
        for (unsigned n = 0; n < 250; ++n) {
            assert(driver_motor_brake_after_overspeed()); /* Center key during automatic braking. */
            assert(driver_motor_set_torque(0, sign * MOTOR_TORQUE_LIMIT_NM));
            recovery_report(sign * 30002);
            assert(last_id == COMMAND_ID && motors[0].brake_started_ms == began);
            assert((int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 2);
            assert(setups == before_setups && stops == before_stops);
        }
        recovery_report(sign * 1500);
        assert((int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 4);
        for (unsigned n = 0; n < MOTOR_BRAKE_SETTLE_MS / 2 + 2; ++n) recovery_report(0);
        tick(); report(ALIGNED | SPEED, ARM, OK, motors[0].setup_sequence, node_sequence[0], 0); tick();
        assert(driver_motor_stopped() && !motors[0].overspeed_braking);
        assert(driver_motor_feedback[0].fault && !driver_motor_enable(0, true));
        assert(!driver_motor_brake_after_overspeed());
        assert(driver_motor_clear_fault() && driver_motor_prepared());
        assert(!driver_motor_feedback[0].enabled);
    }
    recovery_start(1);
    uint32_t began = motors[0].brake_started_ms;
    while (motors[0].overspeed_braking) {
        assert(driver_motor_brake_after_overspeed()); recovery_report(30000);
    }
    assert(now - began == MOTOR_BRAKE_TIMEOUT_MS);
    assert(!motors[0].overspeed_stop && driver_motor_feedback[0].fault);
    assert(!driver_motor_brake_after_overspeed());
    recovery_start(1);
    recovery_report((int32_t)(MOTOR_BRAKE_TRIP_RPM * 10));
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    recovery_start(1);
    report(0xE7 & ~SPEED, ARM, OK, motors[0].setup_sequence, node_sequence[0], 30000); tick();
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    recovery_start(1);
    for (unsigned n = 0; n < 30; ++n) tick();
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    recovery_start(1); assert(driver_motor_estop()); tick();
    assert(!motors[0].overspeed_braking && !driver_motor_brake_after_overspeed());
    recovery_start(1);
    report(0x0278, ARM, OK, motors[0].setup_sequence, node_sequence[0], 30000); tick();
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    assert(!driver_motor_brake_after_overspeed());
    recovery_start(1);
    uint16_t frozen = node_sequence[0];
    for (unsigned n = 0; n < MOTOR_ACK_TIMEOUT_MS && motors[0].overspeed_braking; ++n) {
        report(0xE7, ARM, OK, 11, frozen, 30000); tick();
    }
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    recovery_start(1); driver_motor_error(); tick();
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    recovery_start(1); assert(driver_motor_enable(0, false)); tick(); tick();
    report(ALIGNED | SPEED, ARM, OK, 11, node_sequence[0], 30000); tick();
    unsigned before = setups;
    assert(driver_motor_stopped() && !driver_motor_brake_after_overspeed());
    assert(setups == before); /* A cancelled brake must never restart at speed. */
    puts("Automatic overspeed brake: live session, both signs, no STOP/ARM, watchdogs and no spinning restart PASS");
}
int main(void) {
#if APP_CONTROL_PHASE_SYNC
    running();
    unsigned before = drives;
    ++now;  /* 1 ms by HAL, although the control IRQ advanced one full frame. */
    assert(driver_motor_set_torque(0, .08f));
    driver_motor_tick();
    assert(drives == before+1 && !motors[0].torque_pending);
    driver_motor_tick();
    assert(drives == before+1);
    complete_tx = false;
    assert(driver_motor_set_torque(0, .04f));
    driver_motor_tick();
    assert(driver_motor_set_torque(0, .08f));
    driver_motor_tick();
    assert(motors[0].torque_pending);
    assert(driver_motor_set_torque(0, -.08f));
    regs.TXBTO |= pending;
    pending = 0;
    complete_tx = true;
    driver_motor_tick();
    assert(!motors[0].torque_pending && motors[0].replaced_torque == 1);
    assert((int16_t)get16(sent) * MOTOR_REACTION_SIGN < 0);
#endif
    brake_release_tests();
    post_overspeed_brake_tests();
    stopped_rejection_recovery_tests();
    overspeed_recovery_tests();
    brake_tests();
    trace_tests();
    /* ACK age is unavailable before ARM's first valid advancing ACK, and
     * repeated feedback must not make a stalled command stream look fresh. */
    driver_motor_diag_t diag;
    reset(); idle(ALIGNED|SPEED); driver_motor_get_diag(&diag);
    assert(diag.ack_age_ms == UINT32_MAX);
    arm(); driver_motor_get_diag(&diag); assert(diag.ack_age_ms == UINT32_MAX);
    report(0xE7,ARM,OK,11,get16(sent+6),0); tick();
    driver_motor_get_diag(&diag); assert(diag.ack_age_ms == 0U);
    uint16_t old_ack = motors[0].peer.applied_control_sequence;
    now += 4U; report(0xE7,ARM,OK,11,old_ack,0); tick();
    driver_motor_get_diag(&diag); assert(diag.ack_age_ms == 6U);
    motors[0].progress_ms = UINT32_MAX - 3U; now = 2U;
    driver_motor_get_diag(&diag); assert(diag.ack_age_ms == 6U);
    assert(driver_motor_enable(0,false)); driver_motor_get_diag(&diag);
    assert(diag.ack_age_ms == UINT32_MAX);

    reset();idle(0);assert(isnan(driver_motor_feedback[0].speed_rpm));
    assert(!driver_motor_enable(0,true));assert(driver_motor_prepare());tick();
    report(0,QUERY,0,9,0,0);tick();assert(sent[0]==INIT && get16(sent+2)==10);
    assert(get32(sent+4)==MOTOR_RUN_ILIMIT_MA);
    /* INIT owns its calibration movement and does not require a speed-valid bit. */
    report(POWERED,INIT,2,10,0,2000);tick();assert(driver_motor_busy() && drives==0);
    report(ALIGNED|SPEED,INIT,OK,10,0,0);tick();
    assert(driver_motor_prepared() && !driver_motor_busy() && drives==0);
    arm(); assert(!driver_motor_feedback[0].enabled);
    report(0xE7,ARM,OK,11,65000,0);tick();assert(!driver_motor_feedback[0].enabled); /* Old ACK. */
    report(0xE7,ARM,OK,11,get16(sent+6),0);tick();assert(driver_motor_feedback[0].enabled);
#if APP_BALANCE_LATENCY
    driver_motor_latency_arm();
    regs.TSCV = 65530;
    latency_clock.CYCCNT = 0;
    driver_motor_latency_tick_begin();
    latency_clock.CYCCNT = 85;
    driver_motor_latency_ready(23, UINT32_MAX - 84);
    latency_clock.CYCCNT += 340;
#endif
    assert(driver_motor_set_torque(0,100));tick();
#if APP_BALANCE_LATENCY
    latency_clock.CYCCNT += 17000;
    report(0xE7, ARM, OK, 11, get16(sent+6), 0);
    driver_motor_latency_t row;
    assert(driver_motor_latency_count() == 1 && driver_motor_latency_read(0, &row));
    assert(row.session == 11 && row.sequence == get16(sent+6) && row.iq_2ma == (int16_t)get16(sent));
    assert(row.imu_sequence == 23 && row.publish_to_tick_cycles == 85 && row.tick_to_ready_cycles == 85 && row.ready_to_request_cycles == 340);
    assert(row.request_to_sof_us == 17 && row.request_to_ack_us == 100);
    driver_motor_latency_end();
#endif
    assert(((int32_t)(int16_t)get16(sent) * 2)==MOTOR_REACTION_SIGN*(int32_t)MOTOR_RUN_ILIMIT_MA);
    assert(driver_motor_diag.last_control_iq_ma == ((int32_t)(int16_t)get16(sent) * 2));
    assert(driver_motor_diag.last_control_sequence == get16(sent+6));
    assert(driver_motor_diag.setup_state == SETUP_STREAM);
    assert(driver_motor_set_torque(0,-100));tick();
    assert(((int32_t)(int16_t)get16(sent) * 2)==-MOTOR_REACTION_SIGN*(int32_t)MOTOR_RUN_ILIMIT_MA);
    assert(driver_motor_diag.last_control_iq_ma == ((int32_t)(int16_t)get16(sent) * 2));
    assert(!driver_motor_set_torque(0,NAN));
    /* Fresh heartbeats with frozen ACK must still trip in 20 ms. */
    uint16_t frozen=motors[0].peer.applied_control_sequence;
    for(unsigned i=0;i<11;++i){report(0xE7,ARM,OK,11,frozen,0);tick();}
    assert(driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled && stops);

    running();assert(driver_motor_enable(0,false));tick();assert(last_id==STOP_ID);
    assert(!driver_motor_stopped() && !driver_motor_enable(0,true));
    tick();report(ALIGNED|SPEED,ARM,OK,11,1,0);tick();assert(driver_motor_stopped());
    unsigned init_count=setups;arm();assert(setups==init_count+2); /* QUERY+ARM, no INIT. */

    running();report(0xA7,ARM,OK,11,get16(sent+6),0);tick();assert(driver_motor_feedback[0].fault); /* Invalid speed. */
    running();report(0xE7,ARM,OK,11,get16(sent+6),(int32_t)(WHEEL_TRIP_SPEED_RPM*10));tick();assert(driver_motor_feedback[0].fault);
    assert(driver_motor_diag.first_stop.reason==MOTOR_STOP_OVERSPEED);
    assert(driver_motor_diag.first_stop.peer.rpm_x10==(int32_t)(WHEEL_TRIP_SPEED_RPM*10));
    assert(driver_motor_diag.first_stop.peer.status==0xE7);
    tick();report(0x0E68,ARM,OK,11,0,0);tick();
    assert(driver_motor_diag.first_stop.reason==MOTOR_STOP_OVERSPEED);
    assert(driver_motor_diag.first_stop.peer.rpm_x10==(int32_t)(WHEEL_TRIP_SPEED_RPM*10));
    running();report(0xE7,ARM,OK,11,get16(sent+6),-(int32_t)(WHEEL_TRIP_SPEED_RPM*10));tick();assert(driver_motor_feedback[0].fault);
    assert(driver_motor_diag.first_stop.reason==MOTOR_STOP_OVERSPEED);
    running();report(0xF7,ARM,OK,11,get16(sent+6),0);tick();assert(driver_motor_feedback[0].fault); /* Rejected. */
    running();report(0xE7,ARM,OK,11,get16(sent+6),123);tick();
    assert(fabsf(driver_motor_feedback[0].speed_rpm-MOTOR_REACTION_SIGN*12.3f)<0.001f);
    now+=11;driver_motor_tick();assert(driver_motor_feedback[0].fault); /* Scheduler gap. */
    assert(driver_motor_diag.first_stop.reason==MOTOR_STOP_SCHEDULER_GAP);

    reset();idle(ALIGNED|SPEED);assert(driver_motor_prepare());tick();
    report(ALIGNED|SPEED,QUERY,0,9,0,0);tick();
    report(ALIGNED|SPEED,INIT,OK,9,0,0);tick();assert(driver_motor_busy()); /* Wrong setup sequence. */
    now+=101;driver_motor_tick();assert(driver_motor_feedback[0].fault);

    running();complete_tx=false;tick();tick();tick();assert(driver_motor_feedback[0].fault); /* Stuck TX. */
    assert(driver_motor_diag.first_stop.reason==MOTOR_STOP_TX_TIMEOUT);
    complete_tx=true;tick();tick();report(ALIGNED|SPEED|FAULT_BITS,ARM,OK,11,1,0);tick();
    for (unsigned i=0; i<20 && motors[0].setup_state==SETUP_STOPPING; ++i) {
        report(ALIGNED|SPEED|FAULT_BITS,ARM,OK,11,1,0); tick();
    }
    assert(driver_motor_clear_fault());tick();assert(last_id==STOP_ID);tick();
    report(ALIGNED|SPEED|FAULT_BITS,ARM,OK,11,1,0);tick();tick();
    report(ALIGNED|SPEED|FAULT_BITS,ARM,OK,11,1,0);tick();assert(sent[0]==CLEAR);
    report(ALIGNED|SPEED,CLEAR,OK,12,1,0);tick();assert(driver_motor_prepared());
    assert(!driver_motor_feedback[0].enabled);

    /* A stop without an output-off report stays unconfirmed and cannot rearm. */
    running();assert(driver_motor_enable(0,false));tick();
    for(unsigned i=0;i<105;++i){report(0xE7,ARM,OK,11,1,0);tick();}
    assert(driver_motor_feedback[0].fault && !driver_motor_stopped() && !driver_motor_enable(0,true));
    reset();idle(ALIGNED|SPEED);report(0xE7,ARM,OK,10,0,0);tick();
    assert(driver_motor_feedback[0].fault && stops); /* Unexpected output during STOP. */
    reset();idle(ALIGNED|SPEED);assert(driver_motor_enable(0,true));tick();
    report(ALIGNED|SPEED,INIT,OK,10,0,0);tick();
    regs.PSR=1;regs.ECR=0x100;hfdcan1.ErrorCode=HAL_FDCAN_ERROR_PROTOCOL_ARBT;
    driver_motor_can_error(0);tick();assert(!driver_motor_feedback[0].fault);
    report(SESSION|ALIGNED|SPEED,ARM,OK,11,65535,0);tick();
    assert(last_id==COMMAND_ID && get16(sent)==0);
    running();hfdcan1.ErrorCode=HAL_FDCAN_ERROR_PROTOCOL_ARBT;
    driver_motor_can_error(0);tick();assert(driver_motor_feedback[0].fault);
    reset();idle(ALIGNED|SPEED);assert(driver_motor_enable(0,true));tick();
    report(ALIGNED|SPEED,INIT,OK,10,0,0);tick();
    regs.PSR=1;regs.ECR=0x100;hfdcan1.ErrorCode=HAL_FDCAN_ERROR_PROTOCOL_ARBT;
    driver_motor_can_error(0);
    hfdcan1.ErrorCode=HAL_FDCAN_ERROR_PROTOCOL_ARBT;driver_motor_can_error(0);tick();
    assert(driver_motor_feedback[0].fault); /* Second ARM error is fatal. */

    reset();idle(ALIGNED|SPEED);arm();
    for(unsigned i=0;i<26;++i){report(0x67,ARM,OK,11,get16(sent+6),0);tick();}
    assert(driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled);
    /* Advancing ACKs cannot indefinitely extend the power-on deadline. */

    /* A motors[0].peer can keep a healthy heartbeat while silently ignoring INIT.
     * Preserve that evidence before ESTOP replaces it with remote fault 14. */
    reset();idle(0);assert(driver_motor_prepare());tick();
    report(0,QUERY,0,9,0,0);tick();
    assert(driver_motor_diag.request_operation==INIT && driver_motor_diag.request_sequence==10U);
    assert(get32(sent+4)==MOTOR_RUN_ILIMIT_MA);
    now=motors[0].state_started_ms+INIT_TIMEOUT_MS;
    report(0,QUERY,0,9,0,0);driver_motor_tick();
    driver_motor_stop_diag_t first=driver_motor_diag.first_stop;
    assert(first.valid && first.state==SETUP_WAIT && first.state_age_ms==INIT_TIMEOUT_MS);
    assert(first.request_operation==INIT && first.request_sequence==10U);
    assert(first.peer.setup_operation==QUERY && first.peer.setup_result==0U && first.peer.status==0U);
    assert(first.feedback_age_ms==0U && driver_motor_feedback[0].fault);
    tick();report(0x0E08,QUERY,0,9,0,0);tick();
    assert(motors[0].setup_state==SETUP_FAULT && motors[0].peer.status==0x0E08);
    assert(driver_motor_diag.first_stop.timestamp_ms==first.timestamp_ms);
    assert(driver_motor_diag.first_stop.peer.status==0U);
    assert(driver_motor_clear_fault() && !driver_motor_diag.first_stop.valid);

    /* Bus-off recovery must return with SysTick frozen and IRQs masked.
     * Only INIT changes; accepting CLEAR does not enable torque or confirm stop. */
    reset(); idle(ALIGNED|SPEED);
    regs.PSR = FDCAN_PSR_BO; regs.CCCR = FDCAN_CCCR_INIT | 0x100U;
    uint32_t recovery_ms = now; test_irq_mask = 1U;
    assert(driver_motor_clear_fault());
    assert(test_irq_mask == 1U && now == recovery_ms && regs.CCCR == 0x100U);
    assert(motors[0].goal == CLEAR && motors[0].setup_state == SETUP_STOPPING);
    assert(!driver_motor_stopped() && !driver_motor_feedback[0].enabled);
    assert(!driver_motor_clear_fault()); /* No restart of an in-flight clear. */
    test_irq_mask = 0U;
    regs.PSR = 0U;
    driver_motor_can_error(FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE);
    assert(!motors[0].rx_error && motors[0].goal == CLEAR); /* Exit notifications are not faults. */
    tick(); tick();
    report(ALIGNED|SPEED,ARM,OK,11,1,0); tick(); tick();
    report(ALIGNED|SPEED,ARM,OK,11,1,0); tick();
    assert(sent[0] == CLEAR);
    report(ALIGNED|SPEED,CLEAR,OK,12,1,0); tick();
    assert(driver_motor_prepared() && !driver_motor_feedback[0].enabled);

    /* Real error entry must still stop active output. */
    running(); regs.PSR = FDCAN_PSR_BO; driver_motor_can_error(FDCAN_IT_BUS_OFF); tick();
    assert(driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled);
    running(); regs.PSR = FDCAN_PSR_EP; driver_motor_can_error(FDCAN_IT_ERROR_PASSIVE); tick();
    assert(driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled);

    /* A bus that never recovers uses existing STOP deadlines, not a busy wait. */
    reset(); idle(ALIGNED|SPEED); regs.PSR = FDCAN_PSR_BO; regs.CCCR = FDCAN_CCCR_INIT;
    assert(driver_motor_clear_fault()); complete_tx = false;
    for (unsigned i = 0; i < 110U; ++i) tick();
    assert(driver_motor_feedback[0].fault && !driver_motor_stopped());

    reset(); idle(ALIGNED|SPEED); regs.PSR = FDCAN_PSR_BO;
    regs.CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CSA;
    assert(!driver_motor_clear_fault());
    assert(regs.CCCR == (FDCAN_CCCR_INIT | FDCAN_CCCR_CSA));

    running();now=UINT32_MAX-3;motors[0].last_tick_ms=now;motors[0].progress_ms=now;motors[0].peer_ms=now;
    tick();report(0xE7,ARM,OK,11,get16(sent+6),0);tick();tick();assert(!driver_motor_feedback[0].fault);
    reset();
    for (int sign = -1; sign <= 1; sign += 2) {
        sample_iq_ma = sign * 40000; sample_vq_mv = -sign * 30001;
        report(ALIGNED|SPEED,QUERY,0,9,0,0); tick();
        assert(motors[0].received.iq_ma == sign * 40000 && motors[0].received.vq_mv == -sign * 30001);
        assert(driver_motor_protocol_feedback[0].iq_ma == sign * 40000);
        assert(driver_motor_protocol_feedback[0].vbus_mv == 48000U);
        assert(driver_motor_protocol_feedback[0].ilimit_ma == MOTOR_RUN_ILIMIT_MA);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        running();
        assert(driver_motor_set_torque(0, (float)sign * 100.0f)); tick();
        sample_iq_ma = sign * 50000; sample_vq_mv = -sign * 20001;
        report(0xE7,ARM,OK,11,get16(sent+6),0); tick();
        regs.PSR = FDCAN_PSR_BO; driver_motor_can_error(FDCAN_IT_BUS_OFF); tick();
        assert(driver_motor_diag.first_stop.valid);
        assert(driver_motor_diag.first_stop.iq_cmd_ma == sign * MOTOR_REACTION_SIGN * (int32_t)MOTOR_RUN_ILIMIT_MA);
        assert(driver_motor_diag.first_stop.peer.iq_ma == sign * 50000);
        assert(driver_motor_diag.first_stop.peer.vq_mv == -sign * 20001);
        assert(driver_motor_diag.first_stop.peer.vbus_mv == 48000U);
    }
    sample_iq_ma = sample_vq_mv = 0;
    reset();
    const int16_t voltages[] = {INT16_MIN, -1, 0, 1, INT16_MAX};
    for (unsigned i = 0; i < sizeof(voltages) / sizeof(voltages[0]); ++i) {
        sample_vq_mv = voltages[i]; sample_vbus_mv = i ? UINT16_MAX : 0U;
        report(ALIGNED|SPEED,QUERY,0,9,0,0); tick();
        assert(driver_motor_protocol_feedback[0].vq_mv == voltages[i]);
        assert(driver_motor_protocol_feedback[0].vbus_mv == sample_vbus_mv);
        assert(!(driver_motor_protocol_feedback[0].status & POWERED));
        assert(!driver_motor_feedback[0].enabled); /* Cached voltages never imply RUN. */
    }
    /* The two nodes have independent IDs, assemblers, current limits and
     * command streams. In particular, a rear stop never selects flywheel IDs. */
    reset_dual();
    assert(driver_motor_prepare_for(DRIVER_MOTOR_REAR_WHEEL)); tick();
    assert(last_id==0x212U && sent[0]==QUERY);
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    assert(last_id==0x212U && sent[0]==INIT && get32(sent+4)==MOTOR_REAR_ILIMIT_MA);
    report_node(0,ALIGNED|SPEED,QUERY,0,9,0,0); tick();
    assert(driver_motor_diag.setup_state==SETUP_IDLE);
    assert(driver_motor_busy_for(DRIVER_MOTOR_REAR_WHEEL));
    assert(driver_motor_set_torque(DRIVER_MOTOR_REAR_WHEEL,100.0f));
    assert(fabsf(motors[1].torque_request_nm-MOTOR_REAR_TORQUE_LIMIT_NM)<0.0001f);
    assert(driver_motor_prepared_for(DRIVER_MOTOR_REACTION_WHEEL));
    report_node(1,ALIGNED|SPEED,INIT,OK,10,0,0); tick();
    assert(driver_motor_prepared_for(DRIVER_MOTOR_REAR_WHEEL));
    assert(driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL,true)); tick();
    assert(last_id==0x212U && sent[0]==QUERY);
    report_node(1,ALIGNED|SPEED,INIT,OK,10,0,0); tick();
    assert(last_id==0x212U && sent[0]==ARM && get32(sent+4)==MOTOR_REAR_ILIMIT_MA);
    report_node(1,SESSION|ALIGNED|SPEED,ARM,OK,11,0,0); tick();
    assert(last_id==0x213U && get16(sent)==0);
    report_node(1,0xE7U,ARM,OK,11,get16(sent+6),0); tick();
    assert(driver_motor_feedback[1].enabled && driver_motor_diag.setup_state==SETUP_IDLE);
    assert(driver_motor_set_torque(DRIVER_MOTOR_REAR_WHEEL,0.064f));
    for (unsigned i=0; i<MOTOR_REAR_CONTROL_MS/2; ++i) tick();
    assert(last_id==0x213U && (int16_t)get16(sent)==1000*MOTOR_REAR_SIGN);
    assert(!driver_motor_feedback[0].enabled && driver_motor_diag.setup_state==SETUP_IDLE);
    assert(driver_motor_enable(DRIVER_MOTOR_REAR_WHEEL,false)); tick();
    assert(last_id==0x091U && driver_motor_diag.setup_state==SETUP_IDLE);
    dual_rate_test(false); dual_rate_test(true);
    rear_watchdog_test(false); rear_watchdog_test(true);
    rear_speed_protocol_test();
    /* Preserve the original INIT rejection before host ESTOP latches fault 14. */
    reset_dual(); assert(driver_motor_prepare_for(1)); tick();
    report_node(1,SPEED,QUERY,0,9,0,0); tick();
    report_node(1,0,INIT,27,10,0,0); tick();
    assert(driver_motor_feedback[1].fault && rear_diag.first_stop.valid);
    assert(rear_diag.first_stop.peer.setup_result==27 && rear_diag.first_stop.peer.status==0);
    tick(); report_node(1,0x0E08,INIT,27,10,0,0); tick();
    assert(driver_motor_stopped_for(1));
    assert(rear_diag.first_stop.peer.setup_result==27 && rear_diag.first_stop.peer.status==0);
    assert(driver_motor_clear_fault_for(1));
    puts("Normal FOC driver regression passed");return 0;
}
