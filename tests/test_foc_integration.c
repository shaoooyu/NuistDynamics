/* Exercise the real app and CAN driver together; share the HAL bus fixture. */
#define main driver_regression_main
#include "test_driver_motor.c"
#undef main
#include "../User/app_control.c"
#include "../User/app_moving_bias.c"
#include "../User/app_fault.c"
#include "../User/app_balance.c"
#include "../User/pid.c"
volatile driver_imu_data_t driver_imu_data;
volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;
bool driver_servo_set_angle(float angle) { (void)angle; return true; }
static void cycle(void) {
    driver_imu_data.timestamp_ms = now;
    app_control_tick();tick();
}
static void rear_speed_integration(void) {
    reset_dual(); app_control_init();
    assert(!app_control_rear_speed(60,1000)); cycle();
    assert(last_id==0x212 && sent[0]==QUERY);
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); cycle();
    assert(sent[0]==ARM_SPEED);
    report_node(1,SESSION|ALIGNED|SPEED,ARM_SPEED,OK,10,0,0); cycle();
    assert(last_id==0x214 && wheel_i16(sent)==600*MOTOR_REAR_SIGN && get16(sent+4)==motors[1].setup_sequence);
    for(unsigned i=0;i<12;++i) {
        report_node(1,0x67,ARM_SPEED,OK,10,node_sequence[1],0); cycle();
        assert(motors[1].torque_request_nm==0 && !driver_motor_feedback[1].enabled);
    }
    report_node(1,0xE7,ARM_SPEED,OK,10,node_sequence[1],0); cycle(); cycle();
    uint32_t before=node_drives[0];
    for(unsigned i=0;i<100;++i) {
        if(i%10==0) report_node(1,0xE7,ARM_SPEED,OK,10,node_sequence[1],0);
        cycle();
        assert(app_control_mode==APP_CONTROL_REAR_TEST && !driver_motor_feedback[1].fault);
    }
    assert(node_drives[0]==before && motors[1].torque_request_nm==0 && motors[1].speed_request_rpm==60);
    assert(rear_diag.last_control_rpm_x10*MOTOR_REAR_SIGN==600 && rear_diag.speed_mode);
    assert(rear_diag.last_control_iq_ma==0);
    app_control_rear_stop(); cycle(); assert(last_id==0x091);
    cycle(); report_node(1,ALIGNED|SPEED,ARM_SPEED,OK,10,node_sequence[1],0); cycle(); cycle();
    assert(driver_motor_stopped_for(1) && app_control_mode==APP_CONTROL_STOP);
    assert(!app_control_rear_status().speed_active && motors[1].torque_request_nm==0);
}
static void rear_only_without_flywheel(void) {
    reset();
    node_drives[0]=node_drives[1]=0;
    const driver_motor_config_t cfg[2]={{0x203,0x281},{0x213,0x291}};
    assert(driver_motor_init(cfg)); app_control_init(); tick();
    driver_imu_data=(driver_imu_data_t){0};
    /* Only address 1 responds, including after address 0 discovery/STOP timeout. */
    for(unsigned i=0;i<800;++i) {
        if(i%10==0) report_node(1,0,QUERY,0,9,0,0);
        cycle();
    }
    assert(!driver_motor_feedback[0].valid && driver_motor_feedback[0].fault);
    assert(app_control_mode==APP_CONTROL_STOP && !app_fault_flags);
    assert(app_control_request_balance(true)!=APP_REQUEST_OK);
    assert(app_control_request_prepare()!=APP_REQUEST_OK);
    assert(!app_control_balance_requested());
    assert(!app_control_rear_prepare()); cycle();
    report_node(1,0,QUERY,0,9,0,0); cycle();
    assert(motors[1].operation==INIT);
    report_node(1,ALIGNED|SPEED,INIT,OK,motors[1].setup_sequence,0,0);
    cycle(); cycle(); cycle();
    assert(app_control_mode==APP_CONTROL_STOP && driver_motor_prepared_for(1));
    assert(!app_fault_flags && !rear_stop_pending);

    for(unsigned loss=0;loss<2;++loss) {
        assert(!app_control_rear_speed(30,1000)); cycle();
        report_node(1,ALIGNED|SPEED,INIT,OK,motors[1].setup_sequence,0,0); cycle();
        assert(motors[1].operation==ARM_SPEED);
        report_node(1,SESSION|ALIGNED|SPEED,ARM_SPEED,OK,motors[1].setup_sequence,0,0); cycle();
        for(unsigned i=0;i<100;++i) {
            if(i%10==0) report_node(1,0xE7,ARM_SPEED,OK,motors[1].setup_sequence,node_sequence[1],0);
            cycle();
            assert(app_control_mode==APP_CONTROL_REAR_TEST && !app_fault_flags);
        }
        assert(app_control_rear_status().ready && node_drives[0]==0);
        assert(rear_diag.last_control_rpm_x10==300*MOTOR_REAR_SIGN);
        if(loss) {
            for(unsigned i=0;i<100;++i) cycle();
            assert(!driver_motor_feedback[1].enabled && driver_motor_feedback[1].fault);
            assert(!app_control_rear_status().speed_active);
        } else {
            app_control_rear_stop(); cycle(); cycle();
            report_node(1,ALIGNED|SPEED,ARM_SPEED,OK,motors[1].setup_sequence,node_sequence[1],0);
            cycle(); cycle();
            assert(driver_motor_stopped_for(1) && !rear_stop_pending);
        }
        assert(app_control_mode==APP_CONTROL_STOP && !app_fault_flags);
        assert(app_control_request_balance(true)!=APP_REQUEST_OK);
    }

    /* Once address 0 has been observed, its fault must still block the app. */
    reset_dual(); app_control_init();
    report_node(0,0x0E08,QUERY,0,9,0,0); cycle(); cycle();
    assert(driver_motor_feedback[0].valid && driver_motor_feedback[0].fault);
    assert(app_control_mode==APP_CONTROL_FAULT && (app_fault_flags&APP_FAULT_MOTOR_ERROR));
    assert(app_control_rear_prepare());
}
static void expect_body_response(float roll, float rate, float torque) {
    driver_imu_data.roll_rad = roll;
    driver_imu_data.roll_rate_rad_s = rate;
    report(0xE7,ARM,OK,11,get16(sent+6),0);
    cycle();
    assert(app_control_mode == APP_CONTROL_BALANCE);
    assert(fabsf(app_control_torque_nm - torque) < 0.00001f);
    assert(last_id == COMMAND_ID);
    /* Positive wheel torque opposes positive body roll acceleration. */
    float expected_ma = torque * MOTOR_IQ_MA_PER_NM * MOTOR_REACTION_SIGN;
    assert(fabsf((float)(int16_t)get16(sent) * 2.0f - expected_ma) < 2.1f);
}
static void flywheel_only_with_rear_configured(void) {
    reset();
    const driver_motor_config_t cfg[2]={{0x203,0x281},{0x213,0x291}};
    assert(driver_motor_init(cfg)); app_control_init(); tick();
    report(SPEED,QUERY,0,9,0,0); cycle();
    assert(driver_motor_present_for(1) && !driver_motor_feedback[1].valid);
    assert(!driver_motor_stopped_for(1));
    assert(app_control_request_prepare()==APP_REQUEST_OK);
    cycle(); report(SPEED,QUERY,0,9,0,0); cycle();
    report(ALIGNED|SPEED,INIT,OK,10,0,0); cycle(); cycle();
    assert(app_control_mode==APP_CONTROL_STOP && driver_motor_prepared());
    driver_imu_data=(driver_imu_data_t){.valid=true,.timestamp_ms=now};
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
    cycle(); cycle();
    report(ALIGNED|SPEED,INIT,OK,10,0,0); cycle();
    report(SESSION|ALIGNED|SPEED,ARM,OK,11,0,0); cycle();
    /* Rear discovery and stop confirmation time out during flywheel balance. */
    for(unsigned i=0;i<700;++i) {
        report(0xE7,ARM,OK,11,node_sequence[0],0); cycle();
    }
    assert(app_control_mode==APP_CONTROL_BALANCE && driver_motor_feedback[0].enabled);
    assert(!driver_motor_feedback[1].valid && driver_motor_feedback[1].fault);
    app_control_request_balance(false); cycle(); cycle();
    report(ALIGNED|SPEED,ARM,OK,11,node_sequence[0],0); cycle(); cycle();
    assert(driver_motor_stopped() && app_control_begin_parameter_update());
    app_control_end_parameter_update();
    assert(app_control_request_prepare()==APP_REQUEST_OK);

    /* A rear node already observed must still confirm STOP after disconnect. */
    reset_dual(); app_control_init();
    now+=MOTOR_REAR_FEEDBACK_TIMEOUT_MS+1;
    report_node(0,ALIGNED|SPEED,QUERY,0,9,0,0); cycle();
    assert(app_control_request_prepare()==APP_REQUEST_MOTOR_BUSY);
    assert(app_control_request_balance(true)==APP_REQUEST_MOTOR_BUSY);
    report_node(1,ALIGNED|SPEED,QUERY,0,9,0,0); cycle();
    assert(app_control_request_prepare()==APP_REQUEST_OK);
}
static void operator_brake_integration(void) {
    running(); app_control_init();
    app_control_mode = APP_CONTROL_BALANCE;
    balance_requested = reaction_stop_required = true;
    brake_report(20000);
    assert(app_control_request_balance(false) == APP_REQUEST_OK);
    cycle();
    assert(app_control_mode == APP_CONTROL_STOP && motors[0].braking);
    assert(last_id == COMMAND_ID && (int16_t)get16(sent) < 0);
    assert(!app_control_begin_parameter_update());
    assert(app_control_request_balance(true) == APP_REQUEST_MOTOR_BUSY);
    for (unsigned n = 0; n < 20; ++n) {
        report(0xE7, ARM, OK, 11, node_sequence[0], 10000); cycle();
        assert(motors[0].braking && app_control_torque_nm == 0);
        assert((int16_t)get16(sent) < 0);
    }
    enter_fault(APP_FAULT_CONTROL); cycle();
    assert(!motors[0].braking && last_id == STOP_ID);
    assert(app_control_mode == APP_CONTROL_FAULT);
}
static void overspeed_rejected_stop_integration(void) {
    for (unsigned driver_trip = 0; driver_trip < 2; ++driver_trip) {
        running(); app_control_init();
        driver_imu_data = (driver_imu_data_t){.valid=true, .timestamp_ms=now};
        app_balance_tuning_t tuning = *app_balance_current_tuning();
        tuning.wheel_limit_rpm = 1000;
        app_balance_configure(&tuning);
        app_control_mode = APP_CONTROL_BALANCE;
        balance_requested = reaction_stop_required = true;
        report(0xE7, ARM, OK, 11, node_sequence[0],
               driver_trip ? (int32_t)(WHEEL_TRIP_SPEED_RPM * 10) : 15000);
        tick(); cycle();
        assert(app_control_mode == APP_CONTROL_FAULT);
        assert(driver_motor_enable(0, false)); cycle();
        assert(last_id == STOP_ID);
        assert(app_fault_flags & (driver_trip ? APP_FAULT_MOTOR_ERROR : APP_FAULT_OVERSPEED));
        cycle();
        uint16_t stopped_status = ALIGNED | SPEED | SEQUENCE | REJECTED;
        report(stopped_status, ARM, OK, 11, node_sequence[0], 0); cycle();
        assert(driver_motor_stopped());
        /* Same request order as home CENTER: cancel balance, then clear. */
        assert(app_control_request_balance(false) == APP_REQUEST_OK);
        assert(app_control_clear_fault() == APP_REQUEST_OK); cycle();
        assert(app_control_mode == APP_CONTROL_STOP && !app_fault_flags);
        assert(driver_motor_prepared() && !driver_motor_feedback[0].enabled);
        assert(motors[0].goal != CLEAR && !app_control_balance_requested());
        assert(app_control_request_balance(true) == APP_REQUEST_OK);
        cycle(); cycle();
        report(stopped_status, ARM, OK, 11, node_sequence[0], 0); cycle();
        assert(last_id == SETUP_ID && sent[0] == ARM);
        uint16_t seq = get16(sent + 2);
        report(SESSION | ALIGNED | SPEED, ARM, OK, seq, node_sequence[0], 0); cycle();
        report(0xE7, ARM, OK, seq, node_sequence[0], 0); cycle(); cycle();
        assert(app_control_mode == APP_CONTROL_BALANCE && !app_fault_flags);
    }
    puts("App/driver overspeed + stopped REJECTED: clear and restart without INIT PASS");
}
static void reported_0064_recovery(void) {
    running(); app_control_init();
    driver_imu_data = (driver_imu_data_t){.valid=true, .timestamp_ms=now};
    app_control_mode = APP_CONTROL_BALANCE;
    balance_requested = reaction_stop_required = true;
    report(0x00E7, ARM, OK, 11, node_sequence[0],
           (int32_t)(WHEEL_TRIP_SPEED_RPM * 10) + 2);
    tick(); cycle();
    assert(driver_motor_enable(0, false)); cycle(); cycle();
    report(0x0064, ARM, OK, 11, node_sequence[0], 0); cycle();
    assert(app_control_request_balance(false) == APP_REQUEST_OK);
    /* Field report: FAULT/0x4, state=6, stopped=1, prepared=0, status=0x64,
     * feedback age 17 ms and PSR=0x708. The FOC alignment bit is still set. */
    now += 15;
    regs.PSR = 0x00000708;
    assert(app_control_mode == APP_CONTROL_FAULT && app_fault_flags == 0x4);
    assert(motors[0].setup_state == SETUP_FAULT && driver_motor_stopped());
    assert(!driver_motor_prepared() && !app_control_balance_requested());
    unsigned before = setups, before_stop = stops;
    assert(app_control_clear_fault() == APP_REQUEST_OK);
    assert(app_control_mode == APP_CONTROL_STOP && !app_fault_flags);
    assert(driver_motor_prepared() && !driver_motor_feedback[0].fault);
    assert(!driver_motor_feedback[0].enabled && !app_control_balance_requested());
    assert(setups == before && stops == before_stop && motors[0].goal != CLEAR);
    puts("Field status 0x0064 / PSR 0x708: explicit clear retains calibration PASS");
}
static void fault_brake_integration(void) {
    for (int sign = -1; sign <= 1; sign += 2)
    for (unsigned driver_trip = 0; driver_trip < 2; ++driver_trip) {
        running(); app_control_init();
        driver_imu_data = (driver_imu_data_t){.valid=true, .timestamp_ms=now};
        app_balance_tuning_t tuning = *app_balance_current_tuning();
        tuning.wheel_limit_rpm = driver_trip ? motors[0].trip_rpm : 1500.0f;
        app_balance_configure(&tuning);
        int32_t rpm_x10 = sign * (int32_t)(tuning.wheel_limit_rpm * 10 + 2);
        app_control_mode = APP_CONTROL_BALANCE;
        balance_requested = reaction_stop_required = true;
        report(0xE7, ARM, OK, 11, node_sequence[0], rpm_x10); tick(); cycle();
        assert(app_control_mode == APP_CONTROL_FAULT);
        assert(app_fault_flags == (driver_trip ? APP_FAULT_MOTOR_ERROR : APP_FAULT_OVERSPEED));
        assert(!app_control_balance_requested() && motors[0].overspeed_braking);
        unsigned before_stops = stops, before_setups = setups;
        assert(before_stops == 0);
        uint16_t seq = motors[0].setup_sequence;
        uint32_t began = motors[0].brake_started_ms;
        assert(app_control_request_balance(false) == APP_REQUEST_OK);
        assert(app_control_brake_after_overspeed()); cycle();
        for (unsigned n = 0; n < 250; ++n) {
            report(0xE7, ARM, OK, seq, node_sequence[0], rpm_x10); cycle();
            assert(app_control_mode == APP_CONTROL_FAULT && !app_control_balance_requested());
            assert(motors[0].overspeed_braking && (int16_t)get16(sent) * sign == -(int32_t)MOTOR_BRAKE_ILIMIT_MA / 2);
            assert(last_id == COMMAND_ID && stops == before_stops && setups == before_setups);
            assert(motors[0].setup_sequence == seq && motors[0].brake_started_ms == began);
            assert(app_control_request_balance(true) != APP_REQUEST_OK);
            assert(app_control_clear_fault() != APP_REQUEST_OK);
            assert(!app_control_begin_parameter_update());
        }
        for (unsigned n = 0; n < MOTOR_BRAKE_SETTLE_MS / 2 + 2; ++n) {
            report(0xE7, ARM, OK, seq, node_sequence[0], 0); cycle();
        }
        cycle(); report(0x64, ARM, OK, seq, node_sequence[0], 0); cycle();
        assert(driver_motor_stopped() && !motors[0].overspeed_braking);
        assert(app_control_clear_fault() == APP_REQUEST_OK);
        assert(driver_motor_prepared() && app_control_mode == APP_CONTROL_STOP);
        assert(!app_control_balance_requested() && !driver_motor_feedback[0].enabled);
    }
    puts("Actual +/-1500.2 and +/-3000.2 rpm trips: automatic live-session brake, no STOP/ARM/restart PASS");
}
static void overspeed_brake_fault_priority(void) {
    running(); app_control_init();
    app_control_mode = APP_CONTROL_BALANCE;
    balance_requested = reaction_stop_required = true;
    driver_imu_data = (driver_imu_data_t){.valid=false};
    report(0xE7, ARM, OK, 11, node_sequence[0], 30002); tick();
    assert(motors[0].overspeed_braking);
    cycle();
    assert(app_control_mode == APP_CONTROL_FAULT && app_fault_flags == APP_FAULT_IMU_TIMEOUT);
    assert(!motors[0].overspeed_braking && last_id == STOP_ID);
    assert(!app_control_brake_after_overspeed());
    assert(app_control_balance_requested()); /* Non-speed faults retain original request handling. */
    running(); app_control_init();
    app_control_mode = APP_CONTROL_BALANCE;
    balance_requested = reaction_stop_required = true;
    driver_imu_data = (driver_imu_data_t){.valid=true, .timestamp_ms=now};
    report(0xE7, ARM, OK, 11, node_sequence[0], 30002); tick(); cycle();
    assert(motors[0].overspeed_braking && app_fault_flags == APP_FAULT_MOTOR_ERROR);
    report(0x0278, ARM, OK, 11, node_sequence[0], 30000); cycle();
    assert(!motors[0].overspeed_braking && !motors[0].overspeed_stop);
    assert(last_id == motors[0].estop_id && !app_control_brake_after_overspeed());
    assert(!app_control_balance_requested());
    puts("Automatic brake: concurrent IMU failure and real FOC overcurrent force shutdown PASS");
}
int main(void) {
    overspeed_brake_fault_priority();
    fault_brake_integration();
    reported_0064_recovery();
    overspeed_rejected_stop_integration();
    operator_brake_integration();
    reset();app_control_init();idle(0);
    assert(app_control_request_balance(true) != APP_REQUEST_OK);assert(!app_control_balance_requested());
    assert(app_control_request_prepare() == APP_REQUEST_OK);assert(app_control_mode==APP_CONTROL_PREPARING);
    assert(!app_control_begin_parameter_update());
    assert(app_control_request_balance(true) != APP_REQUEST_OK);assert(!app_control_balance_requested());
    cycle();report(0,QUERY,0,9,0,0);cycle();
    report(POWERED,INIT,2,10,0,2000);cycle();
    assert(app_control_mode==APP_CONTROL_PREPARING); /* IMU not needed for bench INIT. */
    report(ALIGNED|SPEED,INIT,OK,10,0,0);cycle();cycle();
    assert(app_control_mode==APP_CONTROL_STOP && drives==0 && !app_control_balance_requested());
    driver_imu_data=(driver_imu_data_t){.valid=true,.timestamp_ms=now,.roll_rad=0.02f};
    app_balance_tuning_t tuning=*app_balance_current_tuning();
    tuning.loop[1].kp=2; tuning.loop[2].kp=1; tuning.loop[2].output_limit=MOTOR_TORQUE_LIMIT_NM; /* v5 rejects excess limits before configure. */
    app_balance_configure(&tuning);
    assert(app_balance_rate_pid.output_limit==MOTOR_TORQUE_LIMIT_NM);
    app_control_request_balance(true);cycle();cycle();
    assert(app_control_mode==APP_CONTROL_ARMING);
    report(ALIGNED|SPEED,INIT,OK,10,0,0);cycle();
    report(SESSION|ALIGNED|SPEED,ARM,OK,11,65535,0);cycle();
    assert(app_control_mode==APP_CONTROL_ARMING && get16(sent)==0);
    /* Real v22d accepts targets before its 20 ms driver-enable delay expires. */
    for (unsigned i=0;i<12;++i) {
        report(0x67,ARM,OK,11,get16(sent+6),0);cycle();
        assert(app_control_mode==APP_CONTROL_ARMING && get16(sent)==0);
        assert(!driver_motor_feedback[0].fault && !driver_motor_feedback[0].enabled);
    }
    report(0xE7,ARM,OK,11,get16(sent+6),0);cycle();cycle();cycle();
    assert(app_control_mode==APP_CONTROL_BALANCE);
    assert(fabsf(app_control_torque_nm-0.04f)<0.00001f);
    assert((int32_t)(int16_t)get16(sent)*2==1250*MOTOR_REACTION_SIGN);
    /* Operator's convention: left roll/rate/wheel rotation are positive.
     * Verify both directions and damping while returning toward upright. */
    expect_body_response(0.0f, 0.0f, 0.0f);
    expect_body_response(0.01f, 0.0f, 0.02f);
    expect_body_response(-0.01f, 0.0f, -0.02f);
    expect_body_response(0.01f, 0.1f, 0.12f);
    expect_body_response(-0.01f, -0.1f, -0.12f);
    expect_body_response(0.01f, -0.1f, -0.08f);
    expect_body_response(-0.01f, 0.1f, 0.08f);
    /* First bench profile: rate-only damping, no static restoring torque.
     * Configure directly only in this fixture; the UI requires stopped FOC. */
    tuning.loop[1].kp = 0.0f;
    tuning.loop[2].kp = 0.5f;
    app_balance_configure(&tuning);
    expect_body_response(0.01f, 0.0f, 0.0f);
    expect_body_response(0.0f, 0.1f, 0.05f);
    expect_body_response(0.0f, -0.1f, -0.05f);
    tuning.loop[1].kp = 2.0f;
    tuning.loop[2].kp = 1.0f;
    app_balance_configure(&tuning);
    /* Saturation must be visible to the PID, not only clipped inside CAN. */
    driver_imu_data.roll_rate_rad_s=10;cycle();
    assert(app_control_torque_nm==MOTOR_TORQUE_LIMIT_NM);
    app_control_request_balance(false);cycle();
    assert(app_control_mode==APP_CONTROL_STOP && app_control_torque_nm==0);
    assert(!app_control_begin_parameter_update());
    cycle();report(ALIGNED|SPEED,ARM,OK,11,1,0);cycle();
    assert(driver_motor_stopped() && app_control_begin_parameter_update());
    app_control_end_parameter_update();
    assert(app_control_request_prepare() == APP_REQUEST_OK);cycle();
    app_control_request_balance(false);cycle();
    assert(app_control_mode==APP_CONTROL_STOP && last_id==STOP_ID);
    rear_speed_integration();
    rear_only_without_flywheel();
    flywheel_only_with_rear_configured();
    puts("Application/FOC lifecycle integration passed");return 0;
}
