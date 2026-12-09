#include "debug_hooks_fake.h"
/* Host regression harness: real UI and parameter/control APIs, fake I/O.
 * Include UI to inspect desired rows independently of SPI timing. */
#include <assert.h>
#include <stdio.h>
#include "../User/app_ui.c"
#include "../User/tft_graphics.h"

volatile driver_imu_data_t driver_imu_data;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;
static uint32_t test_now, irq_mask;
static bool interrupt_start, tft_busy, tft_error, fail_next;
static bool fail_rear_disable;
static bool motor_unprepared, motor_busy, reject_clear;
static unsigned int rear_disable_attempts;
static driver_key_t event;
static unsigned int sends;
static tft_ui_band_t screen[20];
static tft_ui_band_t pending_band;
static unsigned int pending_row;
#include "flash_fake.h"

uint32_t HAL_GetTick(void) { return test_now; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void)
{
    if (interrupt_start) {
        app_control_mode = APP_CONTROL_ARMING;
        interrupt_start = false;
    }
    irq_mask = 1U;
}
void __set_PRIMASK(uint32_t state) { irq_mask = state; }
bool driver_motor_stopped(void) { return true; }
bool driver_motor_prepared(void) { return !motor_unprepared; }
bool driver_motor_busy(void) { return motor_busy; }
bool driver_motor_prepare(void) { return true; }
bool driver_motor_clear_fault(void)
{
    if (reject_clear) return false;
    driver_motor_feedback[0].fault = false;
    driver_motor_diag.first_stop = (driver_motor_stop_diag_t){0};
    return true;
}
void driver_motor_get_diag(driver_motor_diag_t *diag) { *diag = driver_motor_diag; }
bool driver_motor_enable(driver_motor_id_t id, bool on)
{
    if (id == DRIVER_MOTOR_REAR_WHEEL && !on) {
        ++rear_disable_attempts;
        if (fail_rear_disable) return false;
    }
    return true;
}
bool driver_motor_set_torque(driver_motor_id_t id, float x) { (void)id; (void)x; return true; }
bool driver_motor_set_speed(driver_motor_id_t id, float x) { (void)id; (void)x; return true; }
bool driver_servo_set_angle(float x) { (void)x; return true; }
#include "motor_brake_fake.h"
void driver_key_init(void) { event = DRIVER_KEY_NONE; }
void driver_key_process(uint32_t now) { (void)now; }
driver_key_t driver_key_get_event(void) { driver_key_t key = event; event = DRIVER_KEY_NONE; return key; }
bool driver_tft_init(void) { tft_busy = tft_error = false; memset(screen, 0, sizeof(screen)); return true; }
void driver_tft_process(void)
{
    if (tft_busy) {
        tft_error = fail_next;
        fail_next = false;
        if (!tft_error) (screen[pending_row] = pending_band);
        tft_busy = false;
    }
}
bool driver_tft_busy(void) { return tft_busy; }
bool driver_tft_failed(void) { return tft_error; }
bool driver_tft_ui_strip(uint16_t y, const tft_ui_band_t *band)
{
    assert(!tft_busy && y >= UI_TOP && y + 16U <= 320 && (y - UI_TOP) % 16 == 0);
    for (unsigned int i = 0; i < TFT_UI_SPANS; ++i) {
        const tft_ui_span_t *s = &band->spans[i];
        assert(s->x + s->width <= TFT_WIDTH);
        assert(strlen(s->text) * tft_ui_cell_width(s) <= s->width);
        assert(s->part <= (s->large ? 1U : 0U));
    }
    pending_band = *band;
    pending_row = (y - UI_TOP) / 16;
    tft_busy = true;
    tft_error = false;
    ++sends;
    return true;
}
static void press(driver_key_t key) { event = key; app_ui_process(test_now); }
static void drain(void) { for (unsigned int i = 0; i < 60; ++i) app_ui_process(test_now); }

static void check_layout(void)
{
    for (unsigned int row_index = 0; row_index < UI_ROWS; ++row_index) {
        for (unsigned int i = 0; i < TFT_UI_SPANS; ++i) {
            const tft_ui_span_t *s = &wanted[row_index].spans[i];
            assert(s->x + s->width <= TFT_WIDTH);
            assert(strlen(s->text) * tft_ui_cell_width(s) <= s->width);
            assert(s->part <= (s->large ? 1U : 0U));
            if (s->large && s->part == 0U) {
                assert(row_index + 1U < UI_ROWS);
                const tft_ui_span_t *bottom = &wanted[row_index + 1U].spans[i];
                assert(bottom->large && bottom->part == 1U);
                assert(strcmp(s->text, bottom->text) == 0);
            }
            for (unsigned int j = i + 1U; j < TFT_UI_SPANS; ++j) {
                const tft_ui_span_t *other = &wanted[row_index].spans[j];
                if (s->text[0] && other->text[0])
                    assert(s->x + s->width <= other->x || other->x + other->width <= s->x);
            }
        }
    }
}

static app_capture_state_t fake_capture;
bool app_capture_mark(uint32_t id) { (void)id; return false; }
app_capture_status_t app_capture_status(void) { return (app_capture_status_t){.state=fake_capture}; }
app_capture_perf_t app_capture_perf(void) { return (app_capture_perf_t){0}; }
static void check_local_balance_button(void)
{
    test_now = 1000U;
    app_control_init();
    assert(app_ui_init());
    compose();
    assert(!app_control_balance_requested());
    assert(strcmp(wanted[17].spans[0].text, "BAL OFF") == 0);
    assert(strcmp(wanted[0].spans[1].text, "-- V") == 0);
    assert(strcmp(wanted[17].spans[1].text, "STOP") == 0);
    driver_comm_command = (driver_comm_command_t){0};
    driver_imu_data = (driver_imu_data_t){.roll_rad = 0, .roll_rate_rad_s = 0, .timestamp_ms = test_now, .valid = true};
    driver_motor_feedback[0] = (driver_motor_feedback_t){0, true, false, test_now, true};
    driver_motor_protocol_feedback[0].vbus_mv = 24160U;
    driver_motor_feedback[1] = (driver_motor_feedback_t){0};
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_HOME && !app_control_balance_requested());
    assert(fake_brake_calls > 0); /* Home short press always requests a brake. */
    press(DRIVER_KEY_CENTER_LONG);
    assert(app_control_balance_requested());
    assert(observed_source == APP_SOURCE_UI && observed_operation == APP_OP_START && observed_request == APP_REQUEST_OK);
    press(DRIVER_KEY_CENTER_LONG); /* No repeated toggle while held. */
    assert(app_control_balance_requested());
    assert(strcmp(wanted[0].spans[1].text, "24.16V") == 0);
    assert(strcmp(wanted[17].spans[1].text, "STOP") == 0);
    check_layout();
    /* A second press cancels even before the control interrupt accepts start. */
    press(DRIVER_KEY_CENTER);
    assert(!app_control_balance_requested());
    assert(observed_source == APP_SOURCE_UI && observed_operation == APP_OP_STOP && observed_request == APP_REQUEST_OK);
    press(DRIVER_KEY_CENTER_LONG); /* Stopping must not restart on hold. */
    assert(!app_control_balance_requested());
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP);
    motor_busy = true; /* Holding a press made during braking cannot restart. */
    unsigned brakes = fake_brake_calls;
    press(DRIVER_KEY_CENTER);
    assert(fake_brake_calls == brakes + 1);
    motor_busy = false;
    press(DRIVER_KEY_CENTER_LONG);
    assert(!app_control_balance_requested());
    press(DRIVER_KEY_CENTER);
    assert(!app_control_balance_requested());
    press(DRIVER_KEY_CENTER_LONG);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_ARMING);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);
    compose();
    assert(strcmp(wanted[0].spans[1].text, "24.16V") == 0);
    assert(strcmp(wanted[17].spans[1].text, "BALANCE") == 0);
    app_control_tick(); /* No host or rear feedback required. */
    assert(app_control_mode == APP_CONTROL_BALANCE);

    driver_comm_command = (driver_comm_command_t){.run=true, .steering_rad=0, .rear_motor_speed_rpm=10, .timestamp_ms=test_now, .valid=true};
    app_control_tick(); /* Vehicle speed commands do not enable the bench torque path. */
    fail_rear_disable = true;
    press(DRIVER_KEY_CENTER);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP);
    unsigned int attempts = rear_disable_attempts;
    driver_comm_command.valid = false;
    press(DRIVER_KEY_CENTER);
    assert(!app_control_balance_requested());
    press(DRIVER_KEY_CENTER_LONG);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_ARMING);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_BALANCE);
    assert(rear_disable_attempts == attempts);

    driver_imu_data.valid = false;
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_FAULT);
    compose();
    assert(strcmp(wanted[0].spans[1].text, "24.16V") == 0);
    assert(strcmp(wanted[17].spans[1].text, "FAULT") == 0);
    assert(strcmp(wanted[16].spans[0].text, "IMU TIMEOUT") == 0);
    check_layout();
    press(DRIVER_KEY_CENTER);
    assert(!app_control_balance_requested());
    assert(app_control_mode == APP_CONTROL_STOP);
    assert(observed_source == APP_SOURCE_UI && observed_operation == APP_OP_CLEAR && observed_request == APP_REQUEST_OK);
    app_control_tick();
    assert(app_control_mode == APP_CONTROL_STOP); /* Reset never auto-starts. */
    press(DRIVER_KEY_CENTER_LONG);
    assert(!app_control_balance_requested());
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_MENU);
    selection = ROOT_STATUS;
    press(DRIVER_KEY_CENTER); /* Short press enters STATUS. */
    assert(page == PAGE_HOME);
    press(DRIVER_KEY_CENTER_LONG); /* Continuing that hold cannot start. */
    assert(!app_control_balance_requested());
    press(DRIVER_KEY_CENTER); /* Start candidate cancelled by navigation. */
    press(DRIVER_KEY_LEFT);
    press(DRIVER_KEY_CENTER); /* Short confirmation still opens TUNE. */
    assert(page == PAGE_PARAMS);
    press(DRIVER_KEY_CENTER_LONG);
    assert(page == PAGE_PARAMS && !app_control_balance_requested());
    go(PAGE_HOME, 0U);
    press(DRIVER_KEY_RIGHT);
    assert(page == PAGE_DIAG);
    fail_rear_disable = false;
    driver_comm_command = (driver_comm_command_t){0};
    driver_imu_data = (driver_imu_data_t){0};
    driver_motor_feedback[0] = (driver_motor_feedback_t){0};
}


static void settings(void) {
    app_control_init(); app_ui_init(); app_storage_init();
    driver_motor_feedback[0].fault=false; app_fault_flags=0;
    unsigned before_erase=erase_count;
    control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT); assert(erase_count==before_erase);
    control_go(CT_SPEED,0); begin_edit(); press(DRIVER_KEY_CENTER);
    control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT); assert(erase_count==before_erase);
    assert(!app_config_begin(CONFIG_UI));
    assert(!app_config_set(CONFIG_UI,"filter.rate.mode","on"));
    assert(!app_config_set(CONFIG_UI,"dynamic.rate_low","12.5"));
    assert(!app_config_set(CONFIG_UI,"dynamic.cutoff_hz","2.5"));
    control_go(CT_DYNAMIC,0); begin_edit(); press(DRIVER_KEY_UP); press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    assert(app_config_draft()->dynamic.mode==2 && app_balance_dynamic_mode()==0);
    press(DRIVER_KEY_LEFT); assert(page==PAGE_PARAMS && !app_balance_dynamic_mode());
    assert(erase_count==before_erase);
    fail_erase=true; uint32_t original_revision=app_config_revision();
    press(DRIVER_KEY_LEFT); assert(page==PAGE_PARAMS && !strcmp(notice,"FLASH_IO_ERROR"));
    assert(app_config_draft() && !app_balance_dynamic_mode() && app_config_revision()==original_revision);
    compose(); check_layout(); fail_erase=false;
    press(DRIVER_KEY_LEFT); assert(page==PAGE_MENU && app_balance_dynamic_mode()==2);
    assert(!app_config_draft() && erase_count==before_erase+1);
    app_balance_tuning_t current; assert(app_storage_read_slot(0,&current));
    assert(current.dynamic.mode==2 && current.dynamic.rate_low==12.5f && current.dynamic.cutoff_hz==2.5f);
    /* Mode fields are three-state selectors, including observer mode. */
    control_go(CT_REFERENCE,9); begin_edit();
    assert((unsigned)edit_value==0U); press(DRIVER_KEY_UP); assert((unsigned)edit_value==1U);
    press(DRIVER_KEY_UP); assert((unsigned)edit_value==2U); press(DRIVER_KEY_CENTER);
    assert(app_config_draft()->observer.mode==2.0f);
    press(DRIVER_KEY_LEFT); assert(page==PAGE_PARAMS); press(DRIVER_KEY_LEFT);
    assert(app_balance_current_tuning()->observer.mode==2.0f);
    control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT); assert(erase_count==before_erase+2);
    control_go(CT_COEFF,1); begin_edit(); assert(steps[step_index]==.000001); press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    assert(app_config_draft()->dynamic.w!=app_balance_current_tuning()->dynamic.w);
    fake_capture=APP_CAPTURE_DRAINING; control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT);
    assert(page==PAGE_PARAMS && notice && strstr(notice,"BUSY") && app_config_draft());
    compose(); check_layout(); fake_capture=APP_CAPTURE_EMPTY;
    press(DRIVER_KEY_LEFT); assert(page==PAGE_MENU && !app_config_draft());
    /* Whole draft validation: selecting ON with LP off cannot partially apply. */
    assert(!app_config_begin(CONFIG_UI)); assert(!app_config_set(CONFIG_UI,"filter.rate.mode","off"));
    uint32_t id=app_config_id(app_balance_current_tuning()); control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT);
    assert(page==PAGE_PARAMS && app_config_id(app_balance_current_tuning())==id && app_config_draft());
    app_config_cancel(CONFIG_UI);
    assert(!app_config_begin(CONFIG_SERIAL)); control_go(CT_SPEED,0); begin_edit();
    assert(!editing && notice && strstr(notice,"CONFLICT"));
    control_go(CT_ROOT,0); press(DRIVER_KEY_LEFT); assert(app_config_owner()==CONFIG_SERIAL); app_config_cancel(CONFIG_SERIAL);
    /* Every descriptor has a reachable menu entry, all lists fit, parent cursor restored. */
    bool seen[APP_CONFIG_FIELD_COUNT]={false};
    for(unsigned n=0;n<sizeof(control_menus)/sizeof(control_menus[0]);++n) {
        for(unsigned i=0;i<control_menus[n].count;++i) {
            control_go(n,i); compose(); check_layout();
            int f=control_menus[n].items[i].field; if(f>=0) {assert((unsigned)f<APP_CONFIG_FIELD_COUNT);seen[f]=true;}
        }
        if(n) { press(DRIVER_KEY_LEFT); assert(control_node==control_menus[n].parent && selection==control_menus[n].parent_selection); }
    }
    for(unsigned f=0;f<APP_CONFIG_FIELD_COUNT;++f) assert(seen[f]);
    control_go(CT_RATE,0); compose(); assert(!strcmp(wanted[4].spans[0].text,"Kp")); assert(!strcmp(wanted[7].spans[0].text,"Ki")); assert(!strcmp(wanted[10].spans[0].text,"Kd"));
    go(PAGE_MENU,ROOT_PROFILES); press(DRIVER_KEY_CENTER);
    assert(page==PAGE_PROFILES && menu_count()==2);
    press(DRIVER_KEY_CENTER); assert(page==PAGE_SLOTS && !loading_slot);
    assert(menu_count()==5); compose(); assert(strstr(wanted[4].spans[0].text,"1 USER"));
    assert(strstr(wanted[12].spans[0].text,"5 USER"));
    press(DRIVER_KEY_UP); assert(selection==4); press(DRIVER_KEY_DOWN); assert(selection==0);
    selection=2; press(DRIVER_KEY_CENTER); assert(!strcmp(notice,"PROFILE SAVED"));
    uint32_t saved_id=app_config_id(app_balance_current_tuning());
    assert(!app_config_quick("dynamic.k","150"));
    uint32_t changed_id=app_config_id(app_balance_current_tuning()); assert(changed_id!=saved_id);
    press(DRIVER_KEY_LEFT); assert(page==PAGE_PROFILES && selection==0);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER); assert(page==PAGE_SLOTS && loading_slot);
    selection=2; unsigned load_erases=erase_count;
    assert(!app_config_begin(CONFIG_SERIAL)); press(DRIVER_KEY_CENTER);
    assert(app_config_owner()==CONFIG_SERIAL && app_config_id(app_balance_current_tuning())==changed_id);
    app_config_cancel(CONFIG_SERIAL);
    fake_capture=APP_CAPTURE_DRAINING; press(DRIVER_KEY_CENTER);
    assert(app_config_id(app_balance_current_tuning())==changed_id && !app_config_draft());
    fake_capture=APP_CAPTURE_EMPTY; fail_erase=true; press(DRIVER_KEY_CENTER);
    assert(!strcmp(notice,"FLASH_IO_ERROR") && app_config_id(app_balance_current_tuning())==changed_id);
    assert(erase_count==load_erases); fail_erase=false; press(DRIVER_KEY_CENTER);
    assert(!strcmp(notice,"PROFILE LOADED") && !app_config_draft());
    assert(app_config_id(app_balance_current_tuning())==saved_id && erase_count==load_erases+1);
    assert(!app_control_balance_requested());
    selection=4; press(DRIVER_KEY_CENTER); assert(!strcmp(notice,"EMPTY_SLOT"));
    press(DRIVER_KEY_LEFT); assert(page==PAGE_PROFILES && selection==1);
    press(DRIVER_KEY_LEFT); assert(page==PAGE_MENU && selection==ROOT_PROFILES);
    for(unsigned f=0;f<2;++f) { go(PAGE_PROFILES,f); compose(); check_layout(); }
    for(unsigned f=0;f<5;++f) { go(PAGE_SLOTS,f); compose(); check_layout(); }
}
static void selector_rendering(void) {
    /* Check actual text, not just float edits: integer durations used to go
     * through terms_text(2000) and show INVALID on the observer pages. */
    assert(!app_config_owner());
    for(unsigned node=0;node<sizeof(control_menus)/sizeof(control_menus[0]);++node) {
        for(unsigned i=0;i<control_menus[node].count;++i) {
            const control_item_t *entry=&control_menus[node].items[i];
            if(entry->field<0) continue;
            const app_config_field_t *f=&app_config_fields[entry->field];
            if(!f->integer) continue;
            control_go(node,i); compose(); check_layout();
            unsigned r=4+(i%4)*3+(strlen(entry->label)>5 ? 1 : 0);
            if(!strcmp(f->unit,"ms")) {
                char expected[24]; snprintf(expected,sizeof(expected),"%.0f",(double)app_config_value(shown_config(),entry->field));
                assert(!strcmp(wanted[r].spans[1].text,expected));
                assert(!strcmp(wanted[r].spans[0].text,"ms"));
            }
            if(strcmp(f->unit,"OFF0_SH1_ON2")) continue;
            float original=app_config_value(app_balance_current_tuning(),entry->field);
            press(DRIVER_KEY_CENTER); assert(editing);
            for(unsigned step=0;step<6;++step) {
                press(step<3 ? DRIVER_KEY_UP : DRIVER_KEY_DOWN);
                compose(); check_layout();
                assert(!strcmp(wanted[r].spans[1].text,mode_text((float)edit_value)));
                assert(app_config_value(app_balance_current_tuning(),entry->field)==original);
            }
            assert(edit_value==original); press(DRIVER_KEY_CENTER);
            assert(!editing); assert(!app_config_cancel(CONFIG_UI));
        }
    }
    /* Exercise navigation and commit of all observer choices, then read Flash. */
    for(unsigned mode=0;mode<3;++mode) {
        control_go(CT_ROOT,2); press(DRIVER_KEY_CENTER);
        for(unsigned i=0;i<9;++i) press(DRIVER_KEY_DOWN);
        assert(!strcmp(control_menus[control_node].items[selection].label,"Observer mode"));
        press(DRIVER_KEY_CENTER); assert(editing);
        for(unsigned i=0;i<3 && edit_value!=mode;++i) press(DRIVER_KEY_UP);
        assert(edit_value==mode); compose(); check_layout();
        assert(!strcmp(wanted[8].spans[1].text,mode_text((float)mode)));
        press(DRIVER_KEY_CENTER); press(DRIVER_KEY_LEFT); press(DRIVER_KEY_LEFT);
        assert(page==PAGE_MENU && !app_config_draft());
        assert(app_balance_current_tuning()->observer.mode==(float)mode);
        app_balance_tuning_t saved;
        assert(app_storage_read_slot(0,&saved) && saved.observer.mode==(float)mode);
    }
}

static void reset_confirmation(void) {
    assert(!app_config_quick("reference.trim_deg","0.1"));
    app_balance_tuning_t old=*app_balance_current_tuning(), backup;
    assert(!app_config_save(5)); unsigned erases=erase_count;
    control_go(CT_ROOT,5); press(DRIVER_KEY_CENTER);
    assert(control_node==CT_DEFAULTS && selection==0 && !app_config_draft());
    compose(); check_layout(); press(DRIVER_KEY_CENTER); /* Default selection is Cancel. */
    assert(control_node==CT_ROOT && selection==5 && !app_config_draft());
    press(DRIVER_KEY_CENTER); press(DRIVER_KEY_DOWN);
    assert(!app_config_begin(CONFIG_SERIAL)); press(DRIVER_KEY_CENTER);
    assert(control_node==CT_DEFAULTS && !strcmp(notice,"DRAFT_CONFLICT")); app_config_cancel(CONFIG_SERIAL);
    fake_capture=APP_CAPTURE_DRAINING; press(DRIVER_KEY_CENTER);
    assert(!app_config_draft() && control_node==CT_DEFAULTS); fake_capture=APP_CAPTURE_EMPTY;
    press(DRIVER_KEY_CENTER); assert(control_node==CT_ROOT && app_config_draft());
    assert(!memcmp(app_config_draft(),app_balance_defaults(),sizeof(old)));
    assert(!memcmp(&old,app_balance_current_tuning(),sizeof(old)) && erases==erase_count);
    fail_erase=true; press(DRIVER_KEY_LEFT);
    assert(page==PAGE_PARAMS && app_config_draft() && !strcmp(notice,"FLASH_IO_ERROR"));
    fail_erase=false; press(DRIVER_KEY_LEFT);
    assert(page==PAGE_MENU && !app_config_draft() && erases+1==erase_count);
    assert(!memcmp(app_balance_defaults(),app_balance_current_tuning(),sizeof(old)));
    assert(app_storage_read_slot(5,&backup) && !memcmp(&old,&backup,sizeof(old)));
    assert(!app_control_balance_requested());
}
static void rear_screen(void) {
    app_control_init(); driver_comm_command=(driver_comm_command_t){0};
    driver_motor_feedback[0]=(driver_motor_feedback_t){0};
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=test_now};
    driver_motor_protocol_feedback[1]=(driver_motor_protocol_feedback_t){0};
    fake_rear_stopped=fake_rear_prepared=true; fake_rear_busy=false;
    go(PAGE_MENU,ROOT_FOC_PREPARE); press(DRIVER_KEY_CENTER);
    assert(page==PAGE_EXPERIMENT && menu_count()==5);
    for(unsigned i=0;i<4;++i) press(DRIVER_KEY_DOWN);
    press(DRIVER_KEY_CENTER); assert(page==PAGE_REAR && selection==0);
    press(DRIVER_KEY_CENTER); assert(app_control_mode==APP_CONTROL_REAR_TEST && selection==1);
    assert(!app_control_balance_requested() && !driver_motor_feedback[1].enabled);
    driver_motor_protocol_feedback[1].setup_operation=1;
    driver_motor_protocol_feedback[1].setup_result=2;
    driver_motor_protocol_feedback[1].init_phase=3;
    compose(); check_layout(); assert(!strcmp(wanted[6].spans[0].text,"CALIBRATING"));
    press(DRIVER_KEY_CENTER); assert(app_control_mode==APP_CONTROL_STOP);
    fake_rear_busy=false; app_control_tick();
    /* Repeat INIT; driver completion leaves output off and displays READY. */
    press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    fake_rear_busy=false; driver_motor_protocol_feedback[1].setup_result=3;
    driver_motor_protocol_feedback[1].init_phase=0;
    app_control_tick(); compose(); check_layout();
    assert(app_control_mode==APP_CONTROL_STOP && !strcmp(wanted[3].spans[0].text,"READY"));
    assert(!app_control_balance_requested() && !driver_motor_feedback[1].enabled);
    app_control_tick();
    press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    fake_rear_prepared=false; fake_rear_busy=false;
    driver_motor_feedback[1].fault=true;
    driver_motor_protocol_feedback[1].setup_result=27;
    driver_motor_protocol_feedback[1].status=0x0E08;
    app_control_tick(); compose(); check_layout();
    assert(!strcmp(wanted[3].spans[0].text,"FAULT"));
    assert(!strcmp(wanted[6].spans[0].text,"VBUS RANGE"));
    app_control_tick(); press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER);
    assert(app_control_mode==APP_CONTROL_REAR_TEST && fake_rear_busy);
    driver_motor_feedback[1].fault=false; fake_rear_busy=false;
    driver_motor_protocol_feedback[1].setup_operation=3;
    driver_motor_protocol_feedback[1].setup_result=3;
    driver_motor_protocol_feedback[1].status=0;
    app_control_tick(); compose();
    assert(!strcmp(wanted[3].spans[0].text,"NOT READY"));
    app_control_tick();
    /* No feedback cannot be displayed as ready; normal admission rejects INIT. */
    driver_motor_feedback[1].valid=false; fake_rear_stopped=false;
    go(PAGE_REAR,0); press(DRIVER_KEY_CENTER); compose(); check_layout();
    assert(!strcmp(wanted[3].spans[0].text,"NO LINK"));
    assert(!strcmp(notice,"CHECK LINK / CLEAR"));
    fake_rear_stopped=fake_rear_prepared=true;
    app_control_mode=APP_CONTROL_BALANCE; go(PAGE_REAR,0); press(DRIVER_KEY_CENTER);
    assert(!strcmp(notice,"STOP BALANCE FIRST") && app_control_mode==APP_CONTROL_BALANCE);
    press(DRIVER_KEY_LEFT); assert(page==PAGE_EXPERIMENT && selection==4);
    app_control_init();
    /* Four real-renderer previews: ready, calibrating, rejected, offline. */
    static uint8_t rgb[960*320*3];
    for(unsigned n=0;n<4;++n) {
        driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=n!=3,.timestamp_ms=test_now,.fault=n==2};
        fake_rear_busy=n==1; fake_rear_prepared=n==0;
        driver_motor_protocol_feedback[1]=(driver_motor_protocol_feedback_t){
            .setup_operation=1,.setup_result=n==2 ? 27 : n==1 ? 2 : 3,.init_phase=n==1 ? 3 : 0};
        go(PAGE_REAR,n==1 ? 1 : 0); compose(); check_layout();
        for(unsigned y=UI_TOP;y<UI_TOP+UI_ROWS*16;++y) for(unsigned x=0;x<240;++x) {
            uint16_t c=tft_ui_strip_pixel(x,(y-UI_TOP)%16,&wanted[(y-UI_TOP)/16]);
            size_t o=(y*960+n*240+x)*3;
            rgb[o]=((c>>11)&31)*255/31; rgb[o+1]=((c>>5)&63)*255/63; rgb[o+2]=(c&31)*255/31;
        }
    }
    FILE *f=fopen("build/rear_screen.ppm","wb");assert(f);
    fprintf(f,"P6\n960 320\n255\n");fwrite(rgb,1,sizeof(rgb),f);fclose(f);
    fake_rear_busy=false; fake_rear_prepared=true;
}
static void rear_home_controls(void)
{
    (void)app_config_cancel(app_config_owner());
    app_control_init(); app_ui_init(); test_now=1000U;
    driver_motor_feedback[0]=(driver_motor_feedback_t){0};
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=test_now};
    driver_motor_protocol_feedback[1]=(driver_motor_protocol_feedback_t){0};
    driver_comm_command=(driver_comm_command_t){0};
    fake_rear_stopped=true; fake_rear_prepared=false; fake_rear_busy=false;
    go(PAGE_HOME,0); press(DRIVER_KEY_UP);
    assert(!app_control_rear_status().speed_active && !strcmp(notice,"RUN REAR INIT"));
    fake_rear_prepared=true;
    go(PAGE_REAR,3); press(DRIVER_KEY_CENTER);
    assert(editing && edit_value==20 && menu_count()==4);
    press(DRIVER_KEY_UP); assert(edit_value==21);
    press(DRIVER_KEY_LEFT); press(DRIVER_KEY_UP); assert(edit_value==31);
    press(DRIVER_KEY_RIGHT); press(DRIVER_KEY_RIGHT); press(DRIVER_KEY_DOWN);
    assert(fabs(edit_value-30.9)<.0001);
    assert(app_control_rear_status().setpoint_rpm==20 && !app_control_rear_status().speed_active);
    compose(); check_layout(); unsigned erases=erase_count;
    press(DRIVER_KEY_CENTER);
    assert(!editing && fabsf(app_control_rear_status().setpoint_rpm-30.9f)<.0001f);
    assert(erase_count==erases && !app_config_owner());
    go(PAGE_HOME,0); press(DRIVER_KEY_CENTER); assert(balance_start_armed);
    press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER_LONG);
    assert(app_control_rear_status().continuous && !app_control_balance_requested());
    assert(!strcmp(wanted[12].spans[1].text,"START"));
    driver_motor_feedback[1].enabled=true; app_control_tick();
    test_now+=MOTOR_REAR_TEST_MAX_MS+1; driver_motor_feedback[1].timestamp_ms=test_now;
    app_control_tick(); compose(); check_layout();
    assert(app_control_rear_status().continuous && !strcmp(wanted[12].spans[1].text,"RUN"));
    assert(!strcmp(wanted[14].spans[1].text,"+30.9"));
    assert(!strcmp(wanted[18].spans[0].text,"U:RUN D:STOP"));
    go(PAGE_REAR,3); press(DRIVER_KEY_CENTER); press(DRIVER_KEY_DOWN);
    assert(fabsf(app_control_rear_status().target_rpm-30.9f)<.0001f);
    press(DRIVER_KEY_CENTER);
    assert(fabsf(app_control_rear_status().target_rpm-29.9f)<.0001f);
    assert(app_control_rear_status().continuous);
    /* Console API updates the same displayed target; DOWN can stop it. */
    assert(!app_control_rear_speed(-20,0));
    go(PAGE_HOME,0); compose(); check_layout();
    assert(!strcmp(wanted[14].spans[1].text,"-20.0"));
    press(DRIVER_KEY_DOWN);
    assert(!app_control_rear_status().speed_active && app_control_mode==APP_CONTROL_STOP);
    assert(app_control_rear_status().setpoint_rpm==-20);
    driver_motor_feedback[1].enabled=false; app_control_tick();
    press(DRIVER_KEY_UP); assert(app_control_rear_status().target_rpm==-20);
    press(DRIVER_KEY_DOWN); driver_motor_feedback[1].enabled=false; app_control_tick();
    /* No feedback never starts, and UI initialization never starts a motor. */
    driver_motor_feedback[1].valid=false; press(DRIVER_KEY_UP);
    assert(!app_control_rear_status().speed_active && !strcmp(notice,"CHECK REAR LINK"));
    app_ui_init(); assert(!app_control_rear_status().speed_active);
    app_control_init(); assert(app_control_rear_status().setpoint_rpm==20);

    /* Actual font/layout preview: home ready, home run, rear menu, RPM edit. */
    static uint8_t rgb[960*320*3];
    driver_motor_feedback[1]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=test_now,.speed_rpm=19.6f};
    fake_rear_stopped=fake_rear_prepared=true; fake_rear_busy=false;
    for(unsigned n=0;n<4;++n) {
        if(n==1) {
            assert(!app_control_rear_speed(20,0)); driver_motor_feedback[1].enabled=true; app_control_tick();
        }
        go(n<2 ? PAGE_HOME : PAGE_REAR,n<2 ? 0 : 3);
        if(n==3) { press(DRIVER_KEY_CENTER); press(DRIVER_KEY_UP); }
        compose(); check_layout();
        for(unsigned y=UI_TOP;y<UI_TOP+UI_ROWS*16;++y) for(unsigned x=0;x<240;++x) {
            uint16_t c=tft_ui_strip_pixel(x,(y-UI_TOP)%16,&wanted[(y-UI_TOP)/16]);
            size_t o=(y*960+n*240+x)*3;
            rgb[o]=((c>>11)&31)*255/31; rgb[o+1]=((c>>5)&63)*255/63; rgb[o+2]=(c&31)*255/31;
        }
    }
    FILE *f=fopen("build/rear_home_controls.ppm","wb"); assert(f);
    fprintf(f,"P6\n960 320\n255\n"); fwrite(rgb,1,sizeof(rgb),f); fclose(f);
    app_control_init(); driver_motor_feedback[1]=(driver_motor_feedback_t){0};
    puts("Rear UI: shared RPM, home start/stop, continuous run, edit confirmation and layout PASS");
}
static void preview(void) {
    static uint8_t rgb[960*1280*3];
    const unsigned nodes[]={CT_ROOT,CT_DYNAMIC,CT_DEFAULTS,CT_COEFF,CT_PID,CT_SPEED,CT_ANGLE,CT_RATE,CT_RATE_ADV,CT_FILTER,CT_LIMITS,CT_DRAFT};
    const unsigned selected[]={0,0,0,1,0,0,0,0,0,1,0,0};
    driver_imu_data=(driver_imu_data_t){.valid=true,.timestamp_ms=test_now,.roll_rad=.001f};
    driver_motor_feedback[0]=(driver_motor_feedback_t){.valid=true,.timestamp_ms=test_now,.speed_rpm=1200};
    app_config_begin(CONFIG_UI);
    for(unsigned p=0;p<16;++p) {
        if(p<12) control_go(nodes[p],selected[p]);
        else { editing=false; notice=NULL;
            if(p==12) go(PAGE_MENU,ROOT_PROFILES);
            else if(p==13) go(PAGE_PROFILES,0);
            else { loading_slot=p==15; go(PAGE_SLOTS,2); }
        }
        if(p==3) begin_edit();
        if(p==11) notice="BUSY_STOP_ACK_REQUIRED";
        compose(); check_layout();
        for(unsigned y=UI_TOP;y<UI_TOP+UI_ROWS*16;++y) for(unsigned x=0;x<240;++x) {
            uint16_t c=tft_ui_strip_pixel(x,(y-UI_TOP)%16,&wanted[(y-UI_TOP)/16]);
            size_t o=(((p/4)*320+y)*960+(p%4)*240+x)*3;
            rgb[o]=((c>>11)&31)*255/31; rgb[o+1]=((c>>5)&63)*255/63; rgb[o+2]=(c&31)*255/31;
        }
    }
    FILE *f=fopen("build/control_menu.ppm","wb"); assert(f); fprintf(f,"P6\n960 1280\n255\n"); fwrite(rgb,1,sizeof(rgb),f); fclose(f);
}
int main(void) {
    memset(flash_data,255,sizeof(flash_data)); check_local_balance_button(); settings(); selector_rendering(); reset_confirmation(); preview(); rear_screen(); rear_home_controls();
    /* DMA rejection/retry and local repaint still exercised via real renderer. */
    drain(); fail_next=true; refresh_needed=true; test_now+=100; app_ui_process(test_now); drain(); test_now+=100; drain();
    puts("UI: controls, draft conflict, all fields/pages bounds, render preview passed"); return 0;
}
