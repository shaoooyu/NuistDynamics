/* Full real console/control/config/storage/capture integration, fake hardware only. */
#define main legacy_console_main
#include "test_console_control.c"
#undef main
#include "app_config.h"
#include "app_storage.h"
#include "flash_fake.h"
static void fresh_setup(void) {
    (void)app_config_cancel(app_config_owner()); setup();
    memset(flash_data,255,sizeof(flash_data)); fail_word=-1; fail_erase=false;
    app_storage_init();
}
static void cmd_ok(const char *s) { used=0; command(s); if(!strstr(output,"result=ok")){fprintf(stderr,"CMD FAIL %s OUT %s\n",s,output);} assert(strstr(output,"result=ok")); assert(!strstr(output,"result=error")); }
static void momentum_config(void) {
    fresh_setup();
    assert(app_balance_current_tuning()->momentum.mode==1);
    used=0; command("balance momentum on\n"); assert(strstr(output,"MOMENTUM_REQUIRES_SLOW_ON"));
    assert(!app_config_owner());
    cmd_ok("param begin\n"); cmd_ok("param set slow.mode on\n");
    cmd_ok("param set dynamic.mode on\n"); cmd_ok("param set filter.rate.mode on\n");
    cmd_ok("param set momentum.mode on\n");
    cmd_ok("param set momentum.start_fraction 0.7\n");
    used=0; command("param validate\n"); assert(strstr(output,"MOMENTUM_FRACTION_RANGE"));
    cmd_ok("param set momentum.start_fraction 0.4\n");
    cmd_ok("param set slow.slew_deg_s 0.006\n");
    cmd_ok("param set momentum.slew_max_deg_s 0.001\n");
    used=0; command("param validate\n"); assert(strstr(output,"MOMENTUM_SLEW_RANGE"));
    cmd_ok("param set momentum.slew_max_deg_s 0.01\n");
    used=0; command("param set momentum.gain_max 2.1\n"); assert(strstr(output,"OUT_OF_RANGE"));
    cmd_ok("param apply\n");
    assert(app_balance_current_tuning()->momentum.mode==2);
    app_balance_init(); app_storage_init(); assert(app_balance_current_tuning()->momentum.mode==2);
    used=0; command("balance slow off\n"); assert(strstr(output,"MOMENTUM_REQUIRES_SLOW_ON"));
    cmd_ok("balance momentum shadow\n"); cmd_ok("balance slow off\n");
    app_balance_debug.momentum=(app_momentum_debug_t){.mean_rpm=-2999.999f,.trend_rpm_s=-333.333f,
        .positive_margin_rpm=5999.999f,.negative_margin_rpm=.001f,.outward_horizon_s=.000003f,
        .gain=2,.candidate_rate_rad_s=-.000174533f,.applied_rate_rad_s=-.0001047198f,
        .flags=APP_MOMENTUM_VALID|APP_MOMENTUM_READY|APP_MOMENTUM_OUTWARD|APP_MOMENTUM_SHADOW};
    cmd_ok("@4294967295 balance momentum status\n");
    assert(strstr(output,"flags=") && strstr(output,"cand_rad_s="));
    stopped=false; used=0; command("balance momentum off\n"); assert(strstr(output,"BUSY_STOP_ACK_REQUIRED"));
    stopped=true; cmd_ok("balance momentum off\n");
    puts("Momentum config: dependencies, bounds, persistence, STOP admission and status PASS");
}
static void transactions(void) {
    fresh_setup(); app_balance_tuning_t before=*app_balance_current_tuning();
    assert(!app_storage_has_saved());
    cmd_ok("@42 param begin\n");
    assert(app_config_begin(CONFIG_UI));
    cmd_ok("param set dynamic.rate_low 12.5\n"); cmd_ok("param set dynamic.cutoff_hz 2.5\n"); cmd_ok("param set filter.rate.mode on\n");
    cmd_ok("param set dynamic.mode on\n");
    assert(!memcmp(&before,app_balance_current_tuning(),sizeof(before)));
    command("balance dynamic on\n"); assert(strstr(output,"DRAFT_CONFLICT"));
    const char *bad[]={"param set dynamic.k nan\n","param set dynamic.k inf\n","param set dynamic.k 1x\n","param set dynamic.k 1e999\n","param set dynamic.k 0\n","param set wrong 1\n","param set slow.enabled 1\n","param set filter.rate.mode 1.5\n","param set limit.torque_nm 1.7\n"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) { used=0; command(bad[i]); assert(strstr(output,"result=error")); }
    cmd_ok("param set pid.rate.ki 0.1\n"); cmd_ok("param set pid.rate.kd 0.01\n");
    cmd_ok("param set pid.rate.d_cutoff_hz 15\n");
    cmd_ok("param validate\n"); cmd_ok("param apply\n");
    assert(app_balance_dynamic_mode()==2 && !app_balance_dynamic_blocker());
    assert(app_balance_current_tuning()->dynamic.rate_low==12.5f && app_balance_current_tuning()->dynamic.cutoff_hz==2.5f);
    uint32_t id=app_config_id(app_balance_current_tuning());
    cmd_ok("profile save 3\n"); assert(app_storage_has_saved());
    unsigned erases=erase_count; cmd_ok("profile save 3\n"); assert(erases==erase_count);
    cmd_ok("param begin\n"); cmd_ok("param set dynamic.cutoff_hz 1.5\n");
    cmd_ok("profile save 2\n"); app_balance_tuning_t saved; assert(app_storage_read_slot(2,&saved)); assert(app_config_id(&saved)==id);
    used=0; command("profile load 3\n"); assert(strstr(output,"DRAFT_CONFLICT"));
    assert(app_config_owner()==CONFIG_SERIAL);
    cmd_ok("param apply\n"); assert(app_config_id(app_balance_current_tuning())!=id);
    unsigned load_erases=erase_count;
    cmd_ok("@43 profile load 3\n"); assert(strstr(output,"id=43 result=ok"));
    assert(!app_config_draft() && app_config_id(app_balance_current_tuning())==id);
    assert(erase_count==load_erases+1 && !app_control_balance_requested());
    cmd_ok("profile slots\n"); assert(strstr(output,"occupied=12"));
    const char *invalid[]={"profile load 0\n","profile save 0\n","profile load 6\n","profile load -1\n","profile save 1x\n","profile begin\n","param load 3\n","config begin\n","param preset C\n","profile load 5\n"};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
        used=0; command(invalid[i]); assert(strstr(output,"result=error"));
        assert(!app_config_draft() && app_config_id(app_balance_current_tuning())==id);
    }
    stopped=false; used=0; command("profile load 3\n"); assert(strstr(output,"BUSY_STOP_ACK_REQUIRED")); stopped=true;
    assert(!app_config_draft() && app_config_id(app_balance_current_tuning())==id);
    app_balance_init(); app_storage_init(); assert(app_balance_dynamic_mode()==2); assert(app_config_id(app_balance_current_tuning())==id);
    assert(!app_control_balance_requested());
    /* Fault, stop acknowledgement, start request, recording, draining all reject. */
    app_fault_flags=APP_FAULT_CONTROL; assert(app_config_begin(CONFIG_SERIAL)); app_fault_flags=0;
    stopped=false; assert(app_config_begin(CONFIG_SERIAL)); stopped=true;
    assert(app_control_request_balance(true)==APP_REQUEST_OK); assert(app_config_begin(CONFIG_SERIAL)); app_control_request_balance(false);
    assert(app_capture_stream_start(1)); assert(app_config_begin(CONFIG_UI));
    app_capture_stop(); assert(app_config_begin(CONFIG_SERIAL)); app_capture_stream_finish();
    assert(!app_config_begin(CONFIG_SERIAL));
    assert(app_capture_stream_start(1)); assert(app_config_set(CONFIG_SERIAL,"dynamic.k","200")); assert(app_config_apply(CONFIG_SERIAL));
    app_capture_stop(); app_capture_stream_finish();
    /* Internal boot/owner replacement makes an existing draft stale. */
    app_balance_configure(app_balance_current_tuning()); assert(!strcmp(app_config_apply(CONFIG_SERIAL),"STALE_DRAFT"));
    app_config_cancel(CONFIG_SERIAL);
    cmd_ok("@98 param show\n"); assert(strstr(output,"# cfg limit.wheel_rpm=")); assert(strstr(output,"id=98 result=end"));
    FILE *f=fopen("build/config_readback.txt","wb"); assert(f); fwrite(output,1,used,f); fclose(f);
}
static void power_loss(void) {
    fresh_setup(); assert(app_storage_save(0,app_balance_current_tuning())==APP_STORAGE_OK);
    uint8_t baseline[2][DRIVER_FLASH_AREA_SIZE]; memcpy(baseline,flash_data,sizeof(baseline));
    app_balance_tuning_t old=*app_balance_current_tuning(), next=old; next.dynamic.k=120;
    for(int word=0;word<203;++word) {
        memcpy(flash_data,baseline,sizeof(baseline)); fail_word=-1; app_storage_init();
        assert(!app_config_begin(CONFIG_SERIAL)); assert(!app_config_set(CONFIG_SERIAL,"dynamic.k","120"));
        uint32_t revision=app_config_revision(); fail_word=word; run_during_write=true;
        assert(!strcmp(app_config_apply(CONFIG_SERIAL),"FLASH_IO_ERROR"));
        assert(app_config_owner()==CONFIG_SERIAL && app_config_draft()->dynamic.k==120);
        assert(app_config_revision()==revision && app_config_id(app_balance_current_tuning())==app_config_id(&old));
        run_during_write=false; fail_word=-1; app_config_cancel(CONFIG_SERIAL);
        app_balance_init(); app_storage_init(); assert(app_config_id(app_balance_current_tuning())==app_config_id(&old));
    }
    assert(!app_config_publish(&next));
    app_balance_init(); app_storage_init(); assert(app_config_id(app_balance_current_tuning())==app_config_id(&next));
    /* Corrupt newest CRC-covered payload => previous committed area. */
    flash_data[1][24]^=1; app_balance_init(); app_storage_init(); assert(app_config_id(app_balance_current_tuning())==app_config_id(&old));
    memset(flash_data,255,sizeof(flash_data)); uint32_t v4[]={0x4e445031,4}; memcpy(flash_data[0],v4,sizeof(v4));
    app_balance_init(); app_storage_init(); assert(!app_storage_has_saved()); assert(!app_balance_dynamic_mode());
}
static void current_and_backups(void) {
    fresh_setup(); unsigned erases=erase_count;
    cmd_ok("param begin\n"); cmd_ok("param apply\n");
    assert(erase_count==erases && !app_storage_has_saved());
    cmd_ok("param begin\n"); cmd_ok("param set dynamic.k 120\n");
    uint32_t old_id=app_config_id(app_balance_current_tuning()), revision=app_config_revision();
    fail_erase=true; used=0; command("param apply\n"); assert(strstr(output,"FLASH_IO_ERROR"));
    assert(app_config_draft()->dynamic.k==120 && app_config_id(app_balance_current_tuning())==old_id);
    assert(app_config_revision()==revision && !app_storage_has_saved());
    fail_erase=false; cmd_ok("param apply\n"); assert(erase_count==erases+1);
    app_balance_tuning_t saved; assert(app_storage_read_slot(0,&saved) && saved.dynamic.k==120);
    for(unsigned slot=1;slot<APP_STORAGE_SLOTS;++slot) assert(!app_storage_read_slot(slot,&saved));
    cmd_ok("profile save 4\n");
    cmd_ok("param begin\n"); cmd_ok("param set dynamic.k 130\n"); cmd_ok("param apply\n");
    assert(app_storage_read_slot(4,&saved) && saved.dynamic.k==120);
    erases=erase_count; revision=app_config_revision();
    cmd_ok("param begin\n"); cmd_ok("param set dynamic.k 130\n"); cmd_ok("param apply\n");
    assert(erase_count==erases && app_config_revision()==revision);
    uint8_t baseline[2][DRIVER_FLASH_AREA_SIZE]; memcpy(baseline,flash_data,sizeof(baseline));
    for(int word=0;word<203;++word) {
        memcpy(flash_data,baseline,sizeof(baseline)); app_storage_init();
        fail_word=word; run_during_write=true;
        assert(!strcmp(app_config_load(4),"FLASH_IO_ERROR"));
        assert(!app_config_draft() && app_balance_current_tuning()->dynamic.k==130);
        fail_word=-1; run_during_write=false; app_balance_init(); app_storage_init();
        assert(app_balance_current_tuning()->dynamic.k==130);
        assert(app_storage_read_slot(4,&saved) && saved.dynamic.k==120);
    }
    cmd_ok("profile load 4\n");
    assert(app_storage_read_slot(0,&saved) && saved.dynamic.k==120);
    erases=erase_count; cmd_ok("profile load 4\n"); assert(erase_count==erases);
    app_balance_init(); app_storage_init(); assert(app_balance_current_tuning()->dynamic.k==120);
    assert(!app_control_balance_requested());
    /* Shortcut failure retains the new value for retry; old current survives reboot. */
    fail_erase=true; used=0; command("rate filter on\n"); assert(strstr(output,"FLASH_IO_ERROR"));
    assert(app_config_owner()==CONFIG_SERIAL && app_config_draft()->filter.mode==2);
    assert(app_balance_current_tuning()->filter.mode==0);
    fail_erase=false; cmd_ok("param apply\n");
    app_balance_init(); app_storage_init(); assert(app_balance_current_tuning()->filter.mode==2);
}
static void factory_reset(void) {
    fresh_setup();
    cmd_ok("param begin\n"); cmd_ok("param set pid.angle.kp 14\n");
    cmd_ok("param set reference.trim_deg 0.1\n"); cmd_ok("param set limit.torque_nm 1.2\n");
    cmd_ok("param set dynamic.cutoff_hz 2.5\n"); cmd_ok("param set filter.rate.mode on\n");
    cmd_ok("param set dynamic.mode shadow\n"); cmd_ok("param apply\n");
    cmd_ok("profile save 5\n");
    app_balance_tuning_t old=*app_balance_current_tuning(), backup;
    unsigned erases=erase_count;
    used=0; command("param defaults confirm\n"); assert(strstr(output,"DRAFT_CONFLICT"));
    cmd_ok("param begin\n"); used=0; command("param defaults\n"); assert(strstr(output,"CONFIRM_REQUIRED"));
    assert(!memcmp(&old,app_config_draft(),sizeof(old)));
    used=0; command("param defaults confirm extra\n"); assert(strstr(output,"result=error"));
    cmd_ok("param defaults confirm\n");
    assert(!memcmp(app_balance_defaults(),app_config_draft(),sizeof(old)));
    assert(!memcmp(&old,app_balance_current_tuning(),sizeof(old)) && erases==erase_count);
    cmd_ok("param cancel\n"); assert(!memcmp(&old,app_balance_current_tuning(),sizeof(old)));
    assert(!app_config_begin(CONFIG_UI)); used=0; command("param defaults confirm\n");
    assert(strstr(output,"DRAFT_CONFLICT")); app_config_cancel(CONFIG_UI);
    cmd_ok("param begin\n"); stopped=false; used=0; command("param defaults confirm\n");
    assert(strstr(output,"BUSY_STOP_ACK_REQUIRED")); stopped=true;
    cmd_ok("param defaults confirm\n"); fail_erase=true; used=0; command("param apply\n");
    assert(strstr(output,"FLASH_IO_ERROR") && app_config_draft());
    assert(!memcmp(&old,app_balance_current_tuning(),sizeof(old)));
    fail_erase=false; cmd_ok("param apply\n");
    assert(erase_count==erases+1 && !app_config_draft());
    assert(!memcmp(app_balance_defaults(),app_balance_current_tuning(),sizeof(old)));
    assert(app_storage_read_slot(5,&backup) && !memcmp(&old,&backup,sizeof(old)));
    app_balance_init(); app_storage_init();
    assert(!memcmp(app_balance_defaults(),app_balance_current_tuning(),sizeof(old)));
    assert(!app_control_balance_requested());
    erases=erase_count; cmd_ok("param begin\n"); cmd_ok("param defaults confirm\n"); cmd_ok("param apply\n");
    assert(erase_count==erases);
    cmd_ok("profile load 5\n"); assert(!memcmp(&old,app_balance_current_tuning(),sizeof(old)));
}
static void capture_mode(unsigned mode,bool variable) {
    fresh_setup(); assert(!app_config_begin(CONFIG_SERIAL));
    if(variable) { assert(!app_config_set(CONFIG_SERIAL,"dynamic.rate_low","12.5")); assert(!app_config_set(CONFIG_SERIAL,"dynamic.cutoff_hz","2.5")); }
    assert(!app_config_set(CONFIG_SERIAL,"filter.rate.mode","on"));
    char v[4]; snprintf(v,sizeof(v),"%u",mode); assert(!app_config_set(CONFIG_SERIAL,"dynamic.mode",v));
    assert(!app_config_set(CONFIG_SERIAL,"reference.trim_deg","0.00037"));
    assert(!app_config_set(CONFIG_SERIAL,"pid.speed.ki","0.000001"));
    assert(!app_config_set(CONFIG_SERIAL,"pid.angle.kd","0.0001"));
    assert(!app_config_set(CONFIG_SERIAL,"pid.rate.ki","0.1"));
    assert(!app_config_set(CONFIG_SERIAL,"pid.rate.kd","0.001"));
    assert(!app_config_set(CONFIG_SERIAL,"pid.rate.d_cutoff_hz","15"));
    assert(!app_config_apply(CONFIG_SERIAL));
    cmd_ok("ident configure 21\n"); used=0; command("@9001 ident record\n");
    assert(app_capture_binary_schema()==5); assert(app_control_request_balance(true)==APP_REQUEST_OK);
    for(unsigned n=0;n<160;++n) {
        now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
        driver_imu_data.roll_rad=.0001f*sinf(n*.02f); driver_imu_data.roll_rate_rad_s=.001f*cosf(n*.02f);
        driver_motor_protocol_feedback[0].status=0xe7;
        app_capture_control_begin(); app_control_tick(); app_capture_control_end();
        for(unsigned k=0;k<12;++k) app_debug_process();
    }
    assert(app_control_mode==APP_CONTROL_BALANCE);
    command("@9002 capture stop\n"); assert(app_capture_status().state==APP_CAPTURE_DONE);
    char path[128]; snprintf(path,sizeof(path),"build/refactor_%s_%u.bin",variable ? "variable" : "default",mode); FILE *f=fopen(path,"wb"); assert(f); fwrite(output,1,used,f); fclose(f);
    /* Actual margins use applied output and configured boundaries. */
    app_control_margin_t m=app_control_margins(); assert(m.speed_valid && m.speed_positive==WHEEL_TRIP_SPEED_RPM);
    assert(fabsf(m.command_positive-(1.6f-app_control_torque_nm))<1e-6f);
    driver_motor_feedback[0].valid=false; assert(!app_control_margins().speed_valid && isnan(app_control_margins().speed_positive));
    command("balance stop\n"); app_control_tick();
}

static void ordinary_and_priority(void) {
    for(unsigned bin=0;bin<2;++bin) {
        fresh_setup(); assert(!app_config_begin(CONFIG_SERIAL)); assert(!app_config_set(CONFIG_SERIAL,"dynamic.rate_low","12.5")); assert(!app_config_set(CONFIG_SERIAL,"dynamic.cutoff_hz","2.5")); assert(!app_config_set(CONFIG_SERIAL,"filter.rate.mode","on")); assert(!app_config_apply(CONFIG_SERIAL));
        command(bin ? "@9001 capture stream 500 bin\n" : "@9001 capture stream 500\n");
        for(unsigned n=0;n<12;++n) {
            now+=2; app_capture_control_begin(); app_control_tick(); app_capture_control_end();
            command("\n");
        }
        command("@88 param begin\n"); command("@89 status\n"); command("@9002 capture stop\n");
        assert(app_capture_status().state==APP_CAPTURE_DONE);
        FILE *f=fopen(bin ? "build/refactor_ordinary.bin" : "build/refactor_ordinary.csv","wb"); assert(f); fwrite(output,1,used,f); fclose(f);
    }
    fresh_setup(); assert(!app_config_begin(CONFIG_SERIAL));
    assert(app_control_request_balance(true)==APP_REQUEST_OK); app_control_tick(); app_control_tick();
    tx_busy=true; for(unsigned i=0;i<16;++i) command("info\n");
    command("@91 balance stop\n"); app_control_tick(); assert(app_control_mode==APP_CONTROL_STOP && !app_control_balance_requested());
    assert(app_config_owner()==CONFIG_SERIAL); tx_busy=false; command("\n"); app_config_cancel(CONFIG_SERIAL);
    fresh_setup(); app_balance_tuning_t c=*app_balance_current_tuning(); c.loop[2].output_limit=.1f; assert(!app_config_publish(&c));
    assert(app_control_request_balance(true)==APP_REQUEST_OK); app_control_tick(); app_control_tick();
    driver_imu_data.roll_rad=.05f;
    for(unsigned i=0;i<5;++i) app_control_tick();
    app_control_margin_t m=app_control_margins(); assert(m.base_continuous_ms==10 && m.base_total_ms==10 && m.final_total_ms==0);
    app_control_request_balance(false); app_control_tick(); m=app_control_margins(); assert(m.base_continuous_ms==0 && m.base_total_ms==10);
}
static void queued_capture_end(void) {
    fresh_setup(); cmd_ok("ident configure 21\n");used=0;queued_uart=true;
    command("@9001 ident record\n");
    /* Headers and replies share the same two-slot FIFO. */
    for(unsigned i=0;i<200;++i) {
        if(uart_pending) --uart_pending;
        tx_busy=uart_pending!=0;app_debug_process();
    }
    assert(!uart_pending && app_capture_status().state==APP_CAPTURE_STREAMING);
    for(unsigned i=0;i<3;++i) {
        now+=2;app_capture_control_begin();app_control_tick();app_capture_control_end();
        app_debug_process();
    }
    assert(uart_pending==2 && app_capture_status().queued==1);
    command("@9002 capture stop\n");
    assert(app_capture_status().state==APP_CAPTURE_DRAINING);
    for(unsigned i=0;i<100 && app_capture_status().state!=APP_CAPTURE_DONE;++i) {
        if(uart_pending) --uart_pending;
        tx_busy=uart_pending!=0;app_debug_process();
        /* END submission cannot release capture while UART still owns data. */
        if(uart_pending) assert(app_capture_status().state==APP_CAPTURE_DRAINING);
    }
    assert(!uart_pending && app_capture_status().state==APP_CAPTURE_DONE);
    FILE *f=fopen("build/refactor_queued.bin","wb");assert(f);fwrite(output,1,used,f);fclose(f);
    queued_uart=false;used=0;output[0]=0;
    command("@99 param show\n");assert(strstr(output,"id=99 result=end"));
}
static void phase_profile_metadata(void) {
    /* Fresh current-schema fixtures: no dependence on historical binaries. */
    for(unsigned profile=17;profile<=IDENT_PROFILE_MAX;++profile) {
        fresh_setup();
        char cmd[64];snprintf(cmd,sizeof(cmd),"ident configure %u\n",profile);command(cmd);
        assert(app_identify_snapshot().profile==profile && app_identify_snapshot().phase==IDENT_PREPARED);
        used=0;command("@9001 ident record\n");
        assert(app_capture_binary_schema()==5);
        for(unsigned n=0;n<3;++n) {
            now+=2;app_capture_control_begin();app_control_tick();app_capture_control_end();
            for(unsigned i=0;i<12;++i) app_debug_process();
        }
        command("@9002 capture stop\n");assert(app_capture_status().state==APP_CAPTURE_DONE);
        char path[96];snprintf(path,sizeof(path),"build/phase_metadata_%u.bin",profile);
        FILE *f=fopen(path,"wb");assert(f);assert(fwrite(output,1,used,f)==used);assert(!fclose(f));
    }
}
static void slow_schema_capture(void) {
    fresh_setup();
    assert(!app_config_begin(CONFIG_SERIAL));
    assert(!app_config_set(CONFIG_SERIAL,"filter.rate.mode","on"));
    assert(!app_config_set(CONFIG_SERIAL,"dynamic.mode","on"));
    assert(!app_config_set(CONFIG_SERIAL,"slow.mode","shadow"));
    assert(!app_config_apply(CONFIG_SERIAL));
    cmd_ok("ident configure 21\n"); used=0; command("@9101 ident record\n");
    assert(app_capture_binary_schema()==6);
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
    for(unsigned n=0;n<160;++n) {
        now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
        driver_imu_data.roll_rad=.0001f*sinf(n*.02f); driver_imu_data.roll_rate_rad_s=.001f*cosf(n*.02f);
        driver_motor_protocol_feedback[0].status=0xe7;
        app_capture_control_begin(); app_control_tick(); app_capture_control_end();
        for(unsigned k=0;k<12;++k) app_debug_process();
    }
    command("@9102 capture stop\n"); assert(app_capture_status().state==APP_CAPTURE_DONE);
    FILE *f=fopen("build/refactor_slow.bin","wb"); assert(f); fwrite(output,1,used,f); fclose(f);
    command("balance stop\n"); app_control_tick();
}
static void observer_schema_capture(void) {
    /* Exercise production C encoder and metadata with both active observer
     * modes, including v2 angle-update and rejection diagnostics. */
    for(unsigned mode=1;mode<=2;++mode) {
        fresh_setup();
        assert(!app_config_begin(CONFIG_SERIAL));
        assert(!app_config_set(CONFIG_SERIAL,"observer.mode",mode==1 ? "shadow" : "on"));
        assert(!app_config_apply(CONFIG_SERIAL));
        cmd_ok("ident configure 1\n"); used=0; command("@9001 ident record\n");
        assert(app_capture_binary_schema()==7);
        assert(app_control_request_balance(true)==APP_REQUEST_OK);
        for(unsigned n=0;n<80;++n) {
            now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            ++driver_imu_data.sequence;
            driver_imu_data.roll_rad=n<40 ? 0 : .04f;
            driver_imu_data.roll_rate_rad_s=0;
            driver_motor_protocol_feedback[0].status=0xe7;
            app_capture_control_begin(); app_control_tick(); app_capture_control_end();
            for(unsigned k=0;k<12;++k) app_debug_process();
        }
        assert(app_control_mode==(mode==1 ? APP_CONTROL_BALANCE : APP_CONTROL_FAULT));
        command("@9002 capture stop\n"); assert(app_capture_status().state==APP_CAPTURE_DONE);
        char path[96]; snprintf(path,sizeof(path),"build/refactor_observer_%u.bin",mode);
        FILE *f=fopen(path,"wb"); assert(f); assert(fwrite(output,1,used,f)==used); fclose(f);
    }
}
static void rear_console(void) {
    fresh_setup(); driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=now};
    cmd_ok("rear speed\n"); assert(strstr(output,"period_ms=20"));
    assert(strstr(output,"controller=FOC") && strstr(output,"tuning=foc_default"));
    assert(!strstr(output,"ref_rpm=") && !strstr(output,"kp="));
    const char *bad[]={"rear speed nan\n","rear speed inf\n","rear speed 2000\n",
        "rear speed 40 0\n","rear speed 40 -1\n",
        "rear speed 40 100junk\n","rear speed 40x\n"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        used=0; command(bad[i]); assert(strstr(output,"result=error"));
    }
    char over_duration[64];
    snprintf(over_duration,sizeof(over_duration),"rear speed 40 %lu\n",
             (unsigned long)MOTOR_REAR_TEST_MAX_MS+1UL);
    used=0; command(over_duration); assert(strstr(output,"code=REAR_RANGE"));
    cmd_ok("rear speed 20\n");
    assert(app_control_rear_status().continuous && app_control_rear_status().setpoint_rpm==20);
    driver_motor_feedback[1].enabled=true; app_control_tick();
    now+=MOTOR_REAR_TEST_MAX_MS+5000U; driver_motor_feedback[1].timestamp_ms=now;
    app_control_tick(); assert(app_control_rear_status().speed_active);
    cmd_ok("rear speed -30.5\n");
    assert(app_control_rear_status().setpoint_rpm==-30.5f);
    cmd_ok("rear speed\n"); assert(strstr(output,"continuous=1 set_rpm=-30.5"));
    cmd_ok("rear speed 40 1000\n");
    assert(!app_control_rear_status().continuous);
    uint32_t started=now;
    now=started+999; driver_motor_feedback[1].timestamp_ms=now; app_control_tick();
    assert(app_control_rear_status().speed_active);
    ++now; driver_motor_feedback[1].timestamp_ms=now; app_control_tick();
    assert(!app_control_rear_status().speed_active && app_control_rear_status().setpoint_rpm==40);
    driver_motor_feedback[1].enabled=false; app_control_tick();
    cmd_ok("rear speed 40 1000\n");
    assert(app_control_mode==APP_CONTROL_REAR_TEST && app_control_rear_status().target_rpm==40);
    cmd_ok("rear speed\n"); assert(strstr(output,"speed_active=1"));
    cmd_ok("rear stop\n"); assert(app_control_mode==APP_CONTROL_STOP);
    driver_motor_protocol_feedback[1].setup_operation=1;
    driver_motor_protocol_feedback[1].setup_result=27;
    cmd_ok("rear status\n"); assert(strstr(output,"cause=VBUS_RANGE"));
    cmd_ok("rear diag\n"); assert(strstr(output,"cause=VBUS_RANGE"));
}
#include "storage_migration_checks.h"
static void rear_trace_console(void) {
    fresh_setup(); fake_trace_generation=7; fake_trace_frozen=true; fake_trace_samples=512;
    used=0; command("rear trace start\n");
    assert(strstr(output,"rear_trace=started generation=8") && fake_trace_starts==1);
    used=0; command("rear trace status\n");
    assert(strstr(output,"state=2 samples=512 readable=1 generation=8"));
    used=0; command("rear trace fetch\n");
    for (unsigned n=0;n<5000;++n) app_debug_process();
    assert(strstr(output,"OK SPEEDTRACE source=rear_can"));
    assert(strstr(output,"SPEEDTRACE_ROW 0,1000,8100,-321,300,12340,-50000,-49800,-49990,-120,3"));
    assert(strstr(output,"SPEEDTRACE_ROW 511,3044,419,-321,300,12340,-50000,-49800,-49990,-120,3"));
    assert(strstr(output,"OK SPEEDTRACE END samples=512 crc32="));
    assert(!strstr(output,"result=error"));
    FILE *f=fopen("build/rear_trace_fixture.csv","wb"); assert(f);fwrite(output,1,used,f);fclose(f);
    used=0; fake_trace_extended=true; command("rear trace fetch\n");
    for (unsigned n=0;n<5000;++n) app_debug_process();
    assert(strstr(output,"schema=2"));
    assert(strstr(output,"adc_age_ms,filtered_rpm_x10,p_ma\r\n"));
    assert(strstr(output,"SPEEDTRACE_ROW 511,3044,419,-321,300,12340,-50000,-49800,-49990,-120,3,-300,-25000\r\n"));
    assert(strstr(output,"OK SPEEDTRACE END samples=512 crc32="));
    assert(!strstr(output,"result=error"));
    f=fopen("build/rear_trace_v22_fixture.csv","wb"); assert(f);fwrite(output,1,used,f);fclose(f);
    /* Backpressure must pause requests, then resume with every sample. */
    used=0; command("rear trace fetch\n");
    unsigned requests=fake_trace_requests; tx_busy=true;
    for(unsigned i=0;i<100;++i) app_debug_process();
    assert(fake_trace_requests==requests);tx_busy=false;
    for(unsigned i=0;i<5000;++i) app_debug_process();
    assert(strstr(output,"OK SPEEDTRACE END samples=512"));
    used=0; fake_trace_error=4; command("rear trace fetch\n"); fake_trace_error=0;
    assert(strstr(output,"CAPTURE_CHANGED") && !strstr(output,"OK SPEEDTRACE END"));
    used=0; fake_trace_frozen=false; command("rear trace fetch\n");fake_trace_frozen=true;
    assert(strstr(output,"STOP_AND_CAPTURE_FIRST"));
    used=0; stopped=false;command("rear trace fetch\n");stopped=true;assert(strstr(output,"REAR_STOP_FIRST"));
    used=0;fake_trace_hang=true;command("rear trace start\n");
    command("output cancel\n");assert(fake_trace_state==0);fake_trace_hang=false;
    used=0; command("rear trace status\n");assert(strstr(output,"samples=512"));
    used=0; command("rear trace roll\n");
    assert(strstr(output,"rear_trace=rolling"));
    used=0; command("rear trace brake\n");
    assert(strstr(output,"rear_trace=brake generation=10"));
    used=0; command("rear trace drive\n");
    assert(strstr(output,"rear_trace=drive generation=11 period_ms=24"));
    used=0;command("rear trace info\n");
    assert(strstr(output,"generation=11 launch_observed=1 launch_eligible=1 brake_peak_mv=24500"));
    fake_trace_extended=false;
    assert(mask==0U);puts("Rear trace console: full CSV, signed units, backpressure, error, cancellation PASS");
}
static void rear_capture_ticks(unsigned ticks, bool consume) {
    for (unsigned i=0;i<ticks;++i) {
        now+=CONTROL_PERIOD_MS; test_dwt.CYCCNT+=340000U;
        app_capture_control_begin(); app_capture_control_end();
        if (consume) command("\n");
    }
}
static void rear_stream_console(void) {
    fresh_setup();
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.enabled=true,.timestamp_ms=now};
    driver_motor_protocol_feedback[1]=(driver_motor_protocol_feedback_t){
        .rpm_x10=-123,.iq_ma=-49998,.vq_mv=-760,.vbus_mv=22600,.ilimit_ma=50000,
        .status=0xc0,.applied_control_sequence=41};
    driver_motor_diag.last_control_rpm_x10=-300;driver_motor_diag.last_control_sequence=42;
    driver_motor_protocol_feedback[0].iq_ma=1200; /* Must not export reaction wheel data. */
    unsigned requests=fake_trace_requests;
    command("@9100 capture rear stream\n");
    assert(strstr(output,"# rear_stream_v1 source=can_cache axis=foc_shaft sample_ms=10"));
    assert(strstr(output,"tick,ms,target_rpm,rpm,iq_ma,vq_mv,vbus_mv,limit_ma,feedback_age_ms,flags,foc_status,tx_seq,ack_seq"));
    assert(!strstr(output,"torque_cmd_nm"));
    rear_capture_ticks(5U*APP_DEBUG_SAMPLES*3U,true);
    assert(app_capture_status().state==APP_CAPTURE_STREAMING);
    assert(app_capture_status().count==APP_DEBUG_SAMPLES*3U && !app_capture_status().dropped);
    assert(strstr(output,",-30,-12.3,-49998,-760,22600,50000,2,"));
    assert(strstr(output,",-30,-12.3,-49998,-760,22600,50000,12,"));
    assert(strstr(output,",192,42,41\r\n"));
    command("capture status\n"); assert(strstr(output,"state=streaming"));
    command("capture rear\n"); assert(strstr(output,"CAPTURE_BUSY"));
    command("capture stream 100 bin\n"); assert(strstr(output,"OUTPUT_BUSY"));
    command("capture stop\n");
    assert(app_capture_status().state==APP_CAPTURE_DONE);
    assert(strstr(output,"# stream_end samples=12 dropped=0 ticks=60 "));
    assert(strstr(output,"# end\r\n") && strstr(output,"id=9100 result=end"));
    assert(fake_trace_requests==requests && stopped && driver_motor_diag.last_control_rpm_x10==-300);
    FILE *f=fopen("build/rear_stream_fixture.csv","wb");assert(f);fwrite(output,1,used,f);fclose(f);

    /* UART congestion must retain old rows, count dropped new rows, then drain. */
    fresh_setup(); command("capture rear stream 50 csv\n");
    assert(strstr(output,"sample_ms=20"));tx_busy=true;
    rear_capture_ticks(10U*(APP_DEBUG_SAMPLES+3U),false);
    assert(app_capture_status().queued==APP_DEBUG_SAMPLES && app_capture_status().dropped==3U);
    char a[256],b[256];assert(app_capture_stream_peek(a,sizeof(a))>0);
    command("\n");assert(app_capture_stream_peek(b,sizeof(b))>0 && !strcmp(a,b));
    command("capture stop\n");assert(app_capture_status().state==APP_CAPTURE_DRAINING);
    command("capture rear stream\n");
    tx_busy=false;command("\n");
    assert(app_capture_status().state==APP_CAPTURE_DONE && !app_capture_status().queued);
    assert(strstr(output,"OUTPUT_BUSY") && strstr(output,"# stream_end samples=4 dropped=3 ticks=70 "));
    assert(strstr(output,a));

    /* Immediate stop, cancellation, restarts and finite rear export. */
    fresh_setup();tx_busy=true;command("capture rear stream 100 csv\ncapture stop\n");
    tx_busy=false;command("\n");assert(app_capture_status().state==APP_CAPTURE_DONE);
    assert(strstr(output,"# stream_end samples=0 dropped=0 ticks=0 "));
    used=0;output[0]=0;command("capture rear stream 50\n");rear_capture_ticks(1,false);
    command("output cancel\n");assert(app_capture_status().state==APP_CAPTURE_EMPTY);
    assert(strstr(output,"result=cancelled") && !strstr(output,"# stream_end"));
    command("capture rear stream 100 bin\n");assert(app_capture_status().state==APP_CAPTURE_EMPTY);
    used=0;output[0]=0;command("capture rear\n");rear_capture_ticks(5U*APP_DEBUG_SAMPLES,false);
    command("capture fetch\n");assert(strstr(output,"# rear_capture_v1") && strstr(output,"# end\r\n"));
    command("capture stream 100\n");assert(app_capture_status().state==APP_CAPTURE_STREAMING);
    assert(strstr(output,"# debug_stream_v1"));command("capture stop\n");
    assert(app_capture_status().state==APP_CAPTURE_DONE && mask==0U);
    puts("Rear continuous CSV: fields, wrap, stale age, congestion, stop, cancel, finite compatibility PASS");
}
static void lqr_capture(void) {
    for(unsigned mode=1;mode<=2;++mode) {
        fresh_setup();
        cmd_ok("param begin\n"); cmd_ok("param set lqr.mode on\n");
        used=0; command("param validate\n"); assert(strstr(output,"LQR_REQUIRES_OBSERVER_ON"));
        cmd_ok("param set observer.mode on\n");
        used=0; command("param validate\n"); assert(strstr(output,"LQR_REQUIRES_RATE_FILTER_ON"));
        cmd_ok("param set filter.rate.mode on\n");
        cmd_ok("param set filter.rate.cutoff_hz 13\n");
        used=0; command("param validate\n"); assert(strstr(output,"LQR_RATE_FILTER_RANGE_4_12"));
        cmd_ok("param set filter.rate.cutoff_hz 6\n");
        cmd_ok("param validate\n");
        cmd_ok("param set filter.rate.cutoff_hz 8\n");
        cmd_ok("param set lqr.mode shadow\n");
        used=0; command("param validate\n"); assert(strstr(output,"LQR_SHADOW_REQUIRES_DYNAMIC_ON"));
        cmd_ok("param set dynamic.mode on\n");
        cmd_ok("param set slow.mode on\n"); cmd_ok("param set momentum.mode on\n");
        cmd_ok(mode==1 ? "param set lqr.mode shadow\n" : "param set lqr.mode on\n");
        if(mode==2) cmd_ok("param set filter.rate.cutoff_hz 6\n");
        cmd_ok("param apply\n");
        app_balance_init(); app_storage_init(); assert(app_balance_current_tuning()->lqr.mode==mode);
        cmd_ok("ident configure 1\n"); used=0; output[0]=0; command("@9001 ident record\n");
        assert(app_capture_binary_schema()==8);
        assert(app_control_request_balance(true)==APP_REQUEST_OK);
        for(unsigned n=0;n<400;++n) {
            now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            ++driver_imu_data.sequence;
            driver_imu_data.roll_rad=.0001f*sinf(n*.02f);
            driver_imu_data.roll_rate_rad_s=.001f*cosf(n*.02f);
            if(mode==2 && n==200) app_balance_rate_pid.derivative=NAN;
            driver_motor_feedback[0].speed_rpm=20;
            driver_motor_protocol_feedback[0].status=0xe7;
            app_capture_control_begin(); app_control_tick(); app_capture_control_end();
            for(unsigned k=0;k<12;++k) app_debug_process();
            if(app_balance_debug.valid) {
                assert(app_balance_debug.lqr.flags&APP_LQR_VALID);
                float expected=mode==1 ? app_balance_debug.lqr.legacy_nm : app_balance_debug.lqr.limited_nm;
                assert(fabsf(app_control_torque_nm-expected)<1e-7f);
            }
        }
        assert(app_control_mode==APP_CONTROL_BALANCE);
        assert(app_config_begin(CONFIG_SERIAL)!=NULL);
        assert(app_balance_current_tuning()->lqr.mode==mode);
        command("@9002 capture stop\n"); assert(app_capture_status().state==APP_CAPTURE_DONE);
        char path[100]; snprintf(path,sizeof(path),"build/lqr_capture_%u.bin",mode);
        FILE *f=fopen(path,"wb");assert(f);assert(fwrite(output,1,used,f)==used);fclose(f);
        /* Actual owner path: injection stays external to private candidate
         * memory, and shared slow state freezes throughout identification. */
        assert(app_identify_configure(1)); app_identify_recording(true);
        assert(app_identify_start(99,now));
        bool injected=false;
        for(unsigned n=0;n<IDENT_BASELINE_TICKS+1000;++n) {
            float prev=app_balance_debug.lqr.limited_nm;
            now+=2; driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            ++driver_imu_data.sequence; driver_imu_data.roll_rad=0; driver_imu_data.roll_rate_rad_s=0;
            app_identify_heartbeat(now); app_control_tick();
            assert(app_control_mode==APP_CONTROL_BALANCE);
            assert(app_balance_debug.lqr.previous_nm==prev);
            app_identify_snapshot_t ident=app_identify_snapshot();
            assert(fabsf(app_control_torque_nm-ident.base_nm-ident.applied_nm)<1e-7f);
            assert(app_balance_debug.slow_flags&APP_SLOW_IDENT);
            if(ident.applied_nm!=0) injected=true;
        }
        assert(injected);
        /* Raw fall protection still stops LQR; no fallback to legacy. */
        driver_imu_data.roll_rad=.3f; app_control_tick();
        assert(app_control_mode==APP_CONTROL_FAULT && app_control_torque_nm==0);
    }
    puts("LQR integration: dependency validation, STOP guard, persistence, actual output, schema8, fall protection PASS");
}
static void equilibrium_capture(void) {
    for(unsigned mode=1;mode<=2;++mode) {
        fresh_setup();
        command("info\n");
        assert(!strstr(output,"REPLY_TOO_LONG") && strstr(output,"config_version=17") && strstr(output,"equilibrium=off,shadow,on"));
        app_balance_tuning_t c=*app_balance_defaults();
        c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
        c.slow.mode=2;c.slow.quiet_ms=500;c.equilibrium.mode=(float)mode;
        c.lqr_wheel_scale=mode==2 ? 1.5f:1;
        c.lqr_response_scale=mode==2 ? 1.5f:1;
        c.momentum.mode=2;
        if(mode==2) {
            assert(!strcmp(app_config_validate(&c),"EQUILIBRIUM_REQUIRES_MOMENTUM_SHADOW_OR_OFF"));
            c.momentum.mode=1;
        }
        assert(!app_config_publish(&c));
        cmd_ok("param begin\n");
        cmd_ok("param set equilibrium.limit_deg 0.5\n");
        cmd_ok("param set equilibrium.slew_deg_s 0.08\n");
        cmd_ok("param set equilibrium.residual_limit_deg 0.2\n");
        assert(!app_config_validate(app_config_draft()));
        cmd_ok("param cancel\n");
        app_balance_init();app_storage_init();
        assert(app_balance_current_tuning()->equilibrium.mode==mode);
        assert(app_balance_current_tuning()->equilibrium.ki==c.equilibrium.ki);
        assert(app_balance_current_tuning()->lqr_wheel_scale==c.lqr_wheel_scale);
        assert(app_balance_current_tuning()->lqr_response_scale==c.lqr_response_scale);
        cmd_ok("ident configure 1\n");used=0;output[0]=0;
        command("@9001 ident record moving\n");
        assert(app_capture_moving() && app_capture_binary_schema()==8);
        assert(app_control_request_balance(true)==APP_REQUEST_OK);
        bool updated=false;
        for(unsigned n=0;n<1100;++n) {
            now+=2;driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            ++driver_imu_data.sequence;driver_imu_data.roll_rad=0;driver_imu_data.roll_rate_rad_s=0;
            driver_motor_feedback[0].speed_rpm=20;driver_motor_protocol_feedback[0].status=0xe7;
            app_capture_control_begin();app_control_tick();app_capture_control_end();
            for(unsigned k=0;k<12;++k) app_debug_process();
            if(app_balance_debug.equilibrium.flags&APP_EQ_UPDATING) updated=true;
        }
        assert(updated && app_control_mode==APP_CONTROL_BALANCE);
        assert(app_config_begin(CONFIG_SERIAL)!=NULL);
        command("@9002 capture stop\n");assert(app_capture_status().state==APP_CAPTURE_DONE);
        char path[100];snprintf(path,sizeof(path),"build/equilibrium_capture_%u.bin",mode);
        FILE *f=fopen(path,"wb");assert(f);assert(fwrite(output,1,used,f)==used);fclose(f);
    }
    puts("Equilibrium integration: configuration constraints, persistence, STOP-only, joint capture PASS");
}
static void fast_capture(void) {
    for(unsigned fixture=1;fixture<=4;++fixture) {
        unsigned profile=fixture==4 ? 2:fixture;
        unsigned mode=profile==1 ? 1:2;
        fresh_setup();
        app_balance_tuning_t c=*app_balance_defaults();
        c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.dynamic.mode=2;
        c.slow.mode=2;c.equilibrium.mode=2;c.momentum.mode=1;c.lqr_wheel_scale=1.5f;
        c.fast_mode=(float)mode;c.fast_profile=(float)profile;c.equilibrium_moving_mode=2;
        c.lqr_feedback_profile=mode==2 ? 1:0;
        c.lqr_response_scale=1.5f;
        assert(!app_config_validate(&c));
        c.lqr_response_scale=profile==3 ? 1.1f:mode==2 ? 1.25f:1;
        if(profile==3) {c.lqr_wheel_scale=1.85f;c.equilibrium.cutoff_hz=.55f;}
        if(profile==2) {c.lqr_feedback_profile=2;c.lqr_wheel_scale=1;c.lqr_response_scale=1;c.equilibrium.cutoff_hz=.5f;}
        if(fixture==4)c.lqr_feedback_profile=3;
        assert(!app_config_publish(&c));
        app_balance_init();app_storage_init();
        assert(app_balance_current_tuning()->fast_mode==mode);
        assert(app_balance_current_tuning()->fast_profile==profile);
        assert(app_balance_current_tuning()->lqr_feedback_profile==c.lqr_feedback_profile);
        assert(app_balance_current_tuning()->lqr_response_scale==c.lqr_response_scale);
        assert(app_balance_current_tuning()->lqr_wheel_scale==c.lqr_wheel_scale);
        assert(app_balance_current_tuning()->equilibrium.cutoff_hz==c.equilibrium.cutoff_hz);
        assert(app_balance_current_tuning()->equilibrium_moving_mode==2);
        cmd_ok("ident configure 1\n");used=0;output[0]=0;
        command("@9001 ident record moving\n");
        assert(app_control_request_balance(true)==APP_REQUEST_OK);
        for(unsigned n=0;n<1100;++n) {
            now+=2;driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
            ++driver_imu_data.sequence;driver_imu_data.roll_rad=.001f*sinf(n*.002f);
            driver_imu_data.roll_rate_rad_s=.001f*cosf(n*.002f);
            driver_motor_feedback[0].speed_rpm=20;driver_motor_protocol_feedback[0].status=0xe7;
            app_capture_control_begin();app_control_tick();app_capture_control_end();
            for(unsigned k=0;k<12;++k)app_debug_process();
        }
        assert(app_control_mode==APP_CONTROL_BALANCE);
        assert(app_config_begin(CONFIG_SERIAL)!=NULL);
        command("@9002 capture stop\n");assert(app_capture_status().state==APP_CAPTURE_DONE);
        char path[100];snprintf(path,sizeof(path),"build/fast_capture_%u.bin",fixture);
        FILE *f=fopen(path,"wb");assert(f);assert(fwrite(output,1,used,f)==used);fclose(f);
    }
    puts("Fast config persistence, STOP-only capture and auxiliary encoder PASS");
}
static void selected_reference_constraints(void) {
    fresh_setup();
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.observer.mode=2;c.filter.mode=2;c.slow.mode=2;
    c.equilibrium.mode=2;c.momentum.mode=1;
    c.upright_rad=.05f;c.roll_reference_limit_rad=.052f;
    c.equilibrium.limit_rad=.001f;c.slow.limit_rad=.005f;
    assert(!app_config_validate(&c)); /* legacy range is inactive */
    c.equilibrium.mode=1;
    assert(!strcmp(app_config_validate(&c),"SLOW_REFERENCE_RANGE"));
    c.equilibrium.mode=2;c.equilibrium.limit_rad=.003f;
    assert(!strcmp(app_config_validate(&c),"EQUILIBRIUM_REFERENCE_RANGE"));
    c.equilibrium.limit_rad=.001f;c.upright_rad=0;
    c.slow.slew_rad_s=.00015f;c.momentum.slew_max_rad_s=.00001f;
    assert(!app_config_validate(&c)); /* monitor is not reference coordination */
    assert(!app_config_publish(&c));
    app_balance_init();app_storage_init();
    assert(!memcmp(app_balance_current_tuning(),&c,sizeof(c)));
    for(unsigned mode=0;mode<2;++mode) {
        c.equilibrium.mode=(float)mode;
        assert(!strcmp(app_config_validate(&c),"MOMENTUM_SLEW_RANGE"));
    }
    c.equilibrium.mode=2;c.momentum.mode=2;
    assert(!strcmp(app_config_validate(&c),"EQUILIBRIUM_REQUIRES_MOMENTUM_SHADOW_OR_OFF"));
    c.momentum.mode=1;c.slow.ki=NAN;
    assert(!strcmp(app_config_validate(&c),"slow.ki")); /* stored fields remain finite */
    puts("Selected reference constraints, dormant fields, reactivation and Flash persistence PASS");
}
static void selected_controller_start(void) {
    fresh_setup();
    app_balance_tuning_t c=*app_balance_defaults();
    c.lqr.mode=2;c.dynamic.mode=2;c.observer.mode=2;c.filter.mode=2;
    c.loop[0].kp=NAN; /* Inject a legacy-only fault after normal validation. */
    c.upright_rad=0;app_balance_configure(&c);
    assert(app_balance_dynamic_blocker());
    driver_imu_data.roll_rad=0;
    assert(app_control_request_balance(true)==APP_REQUEST_OK);
    for(unsigned n=0;n<10;++n) {
        now+=2;driver_imu_data.timestamp_ms=driver_motor_feedback[0].timestamp_ms=now;
        driver_motor_protocol_feedback[0].status=0xE7U;
        app_control_tick();
    }
    assert(app_control_mode==APP_CONTROL_BALANCE && isfinite(app_control_torque_nm));
    assert(app_balance_debug.lqr.flags&APP_LQR_LEGACY_UNAVAILABLE);
    fresh_setup();c.lqr.mode=1;app_balance_configure(&c);
    assert(app_control_request_balance(true)==APP_REQUEST_DYNAMIC_CONFIG);
    puts("Start and arming isolate legacy diagnostics only when LQR owns output PASS");
}
int main(void) {
    selected_controller_start();
    selected_reference_constraints();
    fast_capture();
    equilibrium_capture();
    lqr_capture();
    momentum_config();
    rear_stream_console();
    rear_trace_console();
    legacy_storage_migration();
    transactions(); power_loss(); current_and_backups(); factory_reset(); legacy_console_main(); ordinary_and_priority();
    for(unsigned m=0;m<3;++m) capture_mode(m,true);
    capture_mode(2,false);queued_capture_end();phase_profile_metadata();
    slow_schema_capture();
    observer_schema_capture();
    rear_console();
    puts("Config/control/Flash/console/schema5 integration passed"); return 0;
}

