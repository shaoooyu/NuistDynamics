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

/* Optional contact sheet uses the exact firmware font, coverage and palette.
 * This is a software preview, not a photo or hardware timing verification. */
static void preview(const char *path)
{
    static uint8_t rgb[960U * 960U * 3U];
    const ui_page_t pages[] = {PAGE_HOME, PAGE_MENU, PAGE_DIAG, PAGE_PARAMS,
        PAGE_LOOP, PAGE_LOOP, PAGE_CALIBRATION, PAGE_CALIBRATION, PAGE_PROFILES, PAGE_SLOTS};
    test_now = 1000U;
    driver_imu_data = (driver_imu_data_t){.roll_rad = 0.0061f, .roll_rate_rad_s = -0.0209f, .timestamp_ms = 1000U, .valid = true};
    driver_motor_feedback[0] = (driver_motor_feedback_t){1250.0f, true, false, 1000U, true};
    driver_motor_protocol_feedback[0].vbus_mv = 24160U;
    driver_motor_feedback[1] = (driver_motor_feedback_t){320.0f, true, false, 1000U, true};
    driver_comm_command = (driver_comm_command_t){false, 0.12f, 350.0f, 1000U, true};
    app_control_mode = APP_CONTROL_STOP;
    app_fault_flags = 0U;
    app_control_torque_nm = 0.125f;
    app_storage_get_tuning(&draft);
    draft.loop[2].kp = 1.25f;
    loop_index = 2U;
    field_index = 0U;
    edit_value = 1.35f;
    step_index = 4U;
    for (unsigned int p = 0; p < sizeof(pages) / sizeof(pages[0]); ++p) {
        go(pages[p], 0U);
        if (p == 5U || p == 7U) {
            loop_index = p == 5U ? 2U : 3U;
            field_index = 0U;
            begin_edit();
            edit_value += 0.01f;
        }
        compose();
        check_layout();
        for (unsigned int y = UI_TOP; y < UI_TOP + UI_ROWS * 16U; ++y) {
            ui_row_t *r = &wanted[(y - UI_TOP) / 16U];
            for (unsigned int x = 0; x < 240U; ++x) {
                uint16_t color = tft_ui_strip_pixel(x, (y - UI_TOP) % 16U, r);
                size_t offset = (((p / 4U) * 320U + y) * 960U + (p % 4U) * 240U + x) * 3U;
                rgb[offset] = (uint8_t)(((color >> 11) & 31U) * 255U / 31U);
                rgb[offset + 1U] = (uint8_t)(((color >> 5) & 63U) * 255U / 63U);
                rgb[offset + 2U] = (uint8_t)((color & 31U) * 255U / 31U);
            }
        }
    }
    FILE *file = fopen(path, "wb");
    assert(file != NULL);
    fprintf(file, "P6\n960 960\n255\n");
    assert(fwrite(rgb, sizeof(rgb), 1, file) == 1U);
    fclose(file);
}

static float applied_speed_kp(void)
{
    app_balance_tuning_t tuning;
    app_storage_get_tuning(&tuning);
    return tuning.loop[0].kp;
}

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

    driver_comm_command = (driver_comm_command_t){true, 0, 10, test_now, true};
    app_control_tick(); /* Submit rear enable, then make rear shutdown fail. */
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
    assert(rear_disable_attempts >= attempts + 3U);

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

static void check_fault_display(void)
{
    app_control_init(); assert(app_ui_init());
    motor_unprepared = true;
    press(DRIVER_KEY_CENTER); press(DRIVER_KEY_CENTER_LONG); drain();
    assert(!app_control_balance_requested());
    assert(strcmp(screen[18].spans[0].text, "RUN FOC INIT FIRST") == 0);
    motor_unprepared = false;
    motor_busy = true;
    go(PAGE_MENU, 0U); selection = ROOT_FOC_PREPARE;
    press(DRIVER_KEY_CENTER); drain();
    assert(page == PAGE_MENU);
    assert(strcmp(screen[18].spans[0].text, "MOTOR BUSY") == 0);
    motor_busy = false;

    app_control_mode = APP_CONTROL_FAULT;
    app_fault_flags = APP_FAULT_MOTOR_ERROR;
    driver_motor_feedback[0].fault = true;
    driver_motor_feedback[0].valid = false;
    driver_motor_diag.first_stop = (driver_motor_stop_diag_t){
        .valid = 1U, .reason = MOTOR_STOP_CAN_ERROR, .peer = {.status = 0x0308U}
    };
    go(PAGE_HOME, 0U); compose(); drain(); check_layout();
    assert(strcmp(screen[0].spans[1].text, "-- V") == 0);
    assert(screen[0].surface_color == UI_PANEL);
    assert(strcmp(screen[17].spans[1].text, "FAULT") == 0);
    assert(screen[17].surface_right_color == UI_STATE_FAULT);
    assert(strcmp(screen[16].spans[0].text, "CAN ERROR") == 0);
    press(DRIVER_KEY_RIGHT); drain(); check_layout();
    assert(strcmp(screen[8].spans[1].text, "FAULT") == 0); /* Stale data retains fault. */
    assert(strcmp(screen[13].spans[0].text, "MOTOR ERROR") == 0);
    assert(strcmp(screen[14].spans[0].text, "M1 FIRST STOP") == 0);
    assert(strcmp(screen[15].spans[0].text, "CAN ERROR") == 0);
    assert(strcmp(screen[16].spans[0].text, "FOC CODE 3") == 0);
    assert(strcmp(screen[17].spans[0].text, "FOC STATUS 0x0308") == 0);

    /* All seven flags plus an unknown bit and the record survive pagination. */
    app_fault_flags = 0x8000007FU;
    compose(); drain(); check_layout();
    assert(strcmp(screen[17].spans[0].text, "FALL / ARM ANGLE") == 0);
    assert(strcmp(screen[18].spans[0].text, "< MENU") == 0);
    press(DRIVER_KEY_DOWN); drain(); check_layout();
    assert(strcmp(screen[13].spans[0].text, "WHEEL OVERSPEED") == 0);
    assert(strcmp(screen[14].spans[0].text, "ARMING TIMEOUT") == 0);
    assert(strcmp(screen[15].spans[0].text, "UNKNOWN 0x80000000") == 0);
    press(DRIVER_KEY_DOWN); drain(); check_layout();
    assert(strcmp(screen[13].spans[0].text, "FOC CODE 3") == 0);
    assert(strcmp(screen[14].spans[0].text, "FOC STATUS 0x0308") == 0);
    press(DRIVER_KEY_DOWN); assert(fault_page == 0U);
    press(DRIVER_KEY_UP); assert(fault_page == 2U);

    /* A failed clear is visible and cannot arm balance on the same hold. */
    press(DRIVER_KEY_RIGHT);
    reject_clear = true;
    press(DRIVER_KEY_CENTER); drain();
    assert(strcmp(screen[18].spans[0].text, "CLEAR REJECTED") == 0);
    assert(app_control_mode == APP_CONTROL_FAULT);
    press(DRIVER_KEY_CENTER_LONG);
    assert(!app_control_balance_requested());
    reject_clear = false;
    press(DRIVER_KEY_CENTER); drain(); check_layout();
    assert(app_control_mode == APP_CONTROL_STOP);
    assert(strcmp(screen[18].spans[0].text, "CLEAR REQUESTED") == 0);
    assert(screen[16].spans[0].text[0] == '\0');
    press(DRIVER_KEY_RIGHT); drain(); check_layout();
    assert(strcmp(screen[13].spans[0].text, "No active faults") == 0);
    assert(fault_page == 0U && fault_pages == 1U);
    for (unsigned int i = 14U; i <= 17U; ++i) assert(screen[i].spans[0].text[0] == '\0');
}

int main(int argc, char **argv)
{
    check_local_balance_button();
    check_fault_display();
    /* Menu INIT enters preparation; the long event from that same press
     * must neither cancel preparation nor turn it into a balance start. */
    app_control_init(); assert(app_ui_init());
    go(PAGE_MENU, 0U);
    for (unsigned i = 0U; i < ROOT_FOC_PREPARE; ++i) press(DRIVER_KEY_DOWN);
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_HOME && app_control_mode == APP_CONTROL_PREPARING);
    assert(observed_source == APP_SOURCE_UI && observed_operation == APP_OP_INIT && observed_request == APP_REQUEST_OK);
    press(DRIVER_KEY_CENTER_LONG);
    assert(app_control_mode == APP_CONTROL_PREPARING && !app_control_balance_requested());
    memset(flash_data, 0xFF, sizeof(flash_data));
    app_control_init();
    app_storage_init();
    assert(app_ui_init());
    test_now = 1000;
    driver_comm_command = (driver_comm_command_t){false, -0.1f, 123.0f, 1000, true};
    driver_imu_data = (driver_imu_data_t){.roll_rad = -0.001f, .roll_rate_rad_s = 0.2f, .timestamp_ms = 1000, .valid = true};
    app_ui_process(test_now);
    drain();
    assert(strstr(screen[14].spans[1].text, "+123") && strstr(screen[14].spans[0].text, "-5.73"));
    assert(strstr(wanted[2].spans[1].text, "-0.06"));
    unsigned int stable_sends = sends;
    drain();
    assert(sends == stable_sends);
    /* New samples become visible at 50 ms, not before. Data remains fresh
     * because the real IMU keeps receiving while the UI waits to refresh. */
    driver_imu_data.roll_rad = 0.5f;
    test_now += 49U;
    driver_imu_data.timestamp_ms = test_now;
    app_ui_process(test_now); drain();
    assert(sends == stable_sends && strstr(screen[2].spans[1].text, "-0.06"));
    ++test_now;
    driver_imu_data.timestamp_ms = test_now;
    app_ui_process(test_now); drain();
    assert(strstr(screen[2].spans[1].text, "+28.65"));
    test_now += 201;
    app_ui_process(test_now); drain();
    assert(strstr(screen[14].spans[0].text, "--") && strstr(screen[14].spans[1].text, "--"));

    /* Signed extremes stay intact, both halves erase on font fallback, and
     * all four displayed menu entries lead to their named destination. */
    driver_imu_data = (driver_imu_data_t){.roll_rad = -3.14159265f, .roll_rate_rad_s = -20.0f, .timestamp_ms = test_now, .valid = true};
    driver_motor_feedback[0] = (driver_motor_feedback_t){-12345.0f, true, false, test_now, true};
    driver_comm_command = (driver_comm_command_t){false, -3.14159265f, 1234567.0f, test_now, true};
    compose(); drain(); check_layout();
    assert(strcmp(screen[2].spans[1].text, "-180.00") == 0);
    assert(strcmp(screen[10].spans[0].text, "-12345") == 0);
    assert(!screen[10].spans[0].large && !screen[11].spans[0].text[0]);
    assert(strcmp(screen[14].spans[0].text, "-180.00") == 0);
    assert(strcmp(screen[14].spans[1].text, "+1234567") == 0);
    driver_motor_feedback[0].speed_rpm = INFINITY;
    compose(); drain();
    assert(strcmp(screen[10].spans[0].text, "--") == 0);
    const ui_page_t menu_destinations[] = {PAGE_PARAMS, PAGE_HOME, PAGE_DIAG, PAGE_PROFILES};
    const char *menu_labels[] = {"TUNE", "STATUS", "DIAG", "PROFILE"};
    for (unsigned int i = 0; i < 4U; ++i) {
        go(PAGE_MENU, 0U);
        selection = i; compose();
        assert(strcmp(wanted[3U + 3U * i].spans[0].text, menu_labels[i]) == 0);
        press(DRIVER_KEY_CENTER);
        assert(page == menu_destinations[i]);
        press(DRIVER_KEY_LEFT);
        assert(page == PAGE_MENU && selection == 0U);
    }
    go(PAGE_DIAG, 0); compose(); check_layout();
    assert(strcmp(wanted[0].spans[0].text, "DIAGNOSTICS") == 0);
    driver_imu_data.timestamp_ms = test_now - 100000U;
    compose();
    assert(strcmp(wanted[3].spans[1].text, ">99999") == 0);
    assert(strcmp(wanted[3].spans[2].text, "OLD") == 0);
    go(PAGE_HOME, 0);

    /* Each loop opens directly from TUNE; each parameter edits in place.
     * Composing or changing steps must neither move selection nor apply data. */
    const char *limit_units[] = {"deg", "deg/s", "Nm"};
    app_storage_get_tuning(&draft);
    app_balance_tuning_t original_draft = draft;
    unsigned int original_erases = erase_count;
    for (unsigned int loop = 0U; loop < 3U; ++loop) {
        go(PAGE_PARAMS, loop);
        press(DRIVER_KEY_CENTER);
        assert(page == PAGE_LOOP && loop_index == loop);
        for (unsigned int field = 0U; field < 4U; ++field) {
            go(PAGE_LOOP, field);
            press(DRIVER_KEY_CENTER);
            assert(page == PAGE_LOOP && editing && selection == field && field_index == field);
            press(DRIVER_KEY_CENTER_LONG);
            assert(page == PAGE_LOOP && editing && selection == field);
            unsigned int r = 4U + field * 3U;
            assert(strcmp(wanted[16].spans[0].text, "Change") == 0);
            assert(strcmp(wanted[r + 1U].spans[0].text, "Step 0.001000") == 0);
            assert(wanted[r + 1U].spans[0].compact);
            assert(!wanted[15].spans[0].text[0]);
            assert(strcmp(wanted[16].spans[1].text, "+0.000000") == 0);
            double previous = edit_value;
            press(DRIVER_KEY_LEFT);
            assert(step_index == 4U && edit_value == previous && page == PAGE_LOOP);
            assert(strcmp(wanted[r + 1U].spans[0].text, "Step 0.010000") == 0);
            assert(strcmp(wanted[16].spans[1].text, "+0.000000") == 0);
            press(DRIVER_KEY_RIGHT);
            press(DRIVER_KEY_UP);
            assert(selection == field && edit_value > previous);
            assert(strcmp(wanted[16].spans[1].text, "+0.001000") == 0);
            /* Live refresh must not reset the local edit or its step. */
            double pending_value = edit_value;
            test_now += UI_PERIOD_MS;
            app_ui_process(test_now);
            assert(editing && selection == field && edit_value == pending_value && step_index == 3U);
            char expected[16];
            number(expected, sizeof(expected), edit_value, 6U);
            assert(strcmp(wanted[r].spans[1].text, expected) == 0);
            assert(memcmp(&draft, &original_draft, sizeof(draft)) == 0);
            check_layout();
            press(DRIVER_KEY_CENTER);
            assert(page == PAGE_LOOP && !editing && selection == field);
            assert(modified && erase_count == original_erases);
            assert(strcmp(wanted[14].spans[0].text, limit_units[loop]) == 0);
            for (unsigned int j = 15U; j < 18U; ++j)
                assert(!wanted[j].spans[0].text[0]); /* No LIVE block. */
            /* A second edit compares with the previously confirmed draft. */
            press(DRIVER_KEY_CENTER);
            assert(strcmp(wanted[16].spans[1].text, "+0.000000") == 0);
            press(DRIVER_KEY_DOWN);
            assert(strcmp(wanted[16].spans[1].text, "-0.001000") == 0);
            press(DRIVER_KEY_CENTER);
            draft = original_draft;
            modified = false;
            /* Opening and confirming an untouched value must not dirty the
             * draft, including limits converted between radians/degrees. */
            press(DRIVER_KEY_CENTER);
            press(DRIVER_KEY_CENTER);
            assert(!editing && !modified && memcmp(&draft, &original_draft, sizeof(draft)) == 0);
        }
        press(DRIVER_KEY_LEFT);
        assert(page == PAGE_PARAMS && selection == loop);
    }
    /* Both calibration fields edit without leaving the list, including
     * negative trim, value bounds and the smallest/largest step. */
    go(PAGE_PARAMS, 3U); press(DRIVER_KEY_CENTER);
    assert(page == PAGE_CALIBRATION);
    for (unsigned int i = 0U; i < 2U; ++i) {
        go(PAGE_CALIBRATION, i); press(DRIVER_KEY_CENTER);
        assert(editing && page == PAGE_CALIBRATION && loop_index == 3U + i);
        press(DRIVER_KEY_RIGHT);
        press(DRIVER_KEY_RIGHT);
        press(DRIVER_KEY_RIGHT);
        assert(step_index == 0U && page == PAGE_CALIBRATION);
        assert(strcmp(wanted[6U + i * 6U].spans[0].text, "Step 0.000001") == 0);
        assert(wanted[6U + i * 6U].spans[0].compact);
        assert(!wanted[15].spans[0].text[0]);
        edit_value = edit_original = 0.0f;
        press(DRIVER_KEY_UP);
        assert(strcmp(wanted[5U + i * 6U].spans[1].text, "+0.000001") == 0);
        assert(strcmp(wanted[16].spans[1].text, "+0.000001") == 0);
        press(DRIVER_KEY_DOWN);
        assert(edit_value == 0.0f);
        press(DRIVER_KEY_DOWN);
        assert(i == 0U ? edit_value < 0.0f : edit_value == 0.0f);
        double value_before_step = edit_value;
        press(DRIVER_KEY_RIGHT); /* Minimum wraps to maximum. */
        assert(step_index == 7U && selection == i);
        assert(strcmp(wanted[6U + i * 6U].spans[0].text, "Step 10.000000") == 0);
        press(DRIVER_KEY_LEFT); /* Maximum wraps to minimum. */
        assert(step_index == 0U && selection == i);
        assert(strcmp(wanted[6U + i * 6U].spans[0].text, "Step 0.000001") == 0);
        for (unsigned int j = 0U; j < 8U; ++j) press(DRIVER_KEY_LEFT);
        assert(step_index == 0U && edit_value == value_before_step);
        for (unsigned int j = 0U; j < 8U; ++j) press(DRIVER_KEY_RIGHT);
        assert(step_index == 0U && edit_value == value_before_step);
        edit_value = i == 0U ? 180.0f : 999.0f;
        press(DRIVER_KEY_UP);
        assert(edit_value == (i == 0U ? 180.0f : 999.0f));
        assert(strcmp(wanted[5U + i * 6U].spans[1].text,
                      i == 0U ? "+180.000000" : "+999.000000") == 0);
        check_layout();
        press(DRIVER_KEY_CENTER);
        assert(!editing && page == PAGE_CALIBRATION && selection == i);
        assert(erase_count == original_erases);
        draft = original_draft;
        modified = false;
    }
    go(PAGE_CALIBRATION, 0U);
    draft.upright_rad = 1.0f / DEG_PER_RAD;
    press(DRIVER_KEY_CENTER);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_DOWN);
    assert(strcmp(wanted[16].spans[1].text, "-0.002000") == 0);
    press(DRIVER_KEY_UP); press(DRIVER_KEY_UP);
    assert(strcmp(wanted[16].spans[1].text, "+0.000000") == 0);
    check_layout();
    press(DRIVER_KEY_CENTER);
    draft = original_draft;
    modified = false;
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_PARAMS && selection == 3U);
    go(PAGE_HOME, 0U);

    press(DRIVER_KEY_LEFT); /* menu, TUNE selected */
    assert(selection == 0U);
    press(DRIVER_KEY_CENTER); /* TUNE */
    press(DRIVER_KEY_CENTER); /* speed loop */
    press(DRIVER_KEY_CENTER); /* edit Kp inline */
    assert(page == PAGE_LOOP && editing && field_index == 0);
    press(DRIVER_KEY_UP);
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_LOOP && !editing && modified && applied_speed_kp() == 0.0f);
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_PARAMS && erase_count == 0);
    press(DRIVER_KEY_LEFT); /* auto-save on leaving TUNE */
    assert(page == PAGE_MENU && selection == 0U && erase_count == 1);
    assert(!modified && fabsf(applied_speed_kp() - 0.001f) < 1e-7f);
    assert(irq_mask == 0);

    /* Reject the entire transaction for a state change before commit, a
     * local balance request, and nonfinite/negative values. Preserve applied parameters. */
    app_balance_tuning_t tuning;
    app_storage_get_tuning(&tuning);
    tuning.loop[0].kp = 7.0f;
    const app_balance_tuning_t before = *app_balance_current_tuning();
    interrupt_start = true;
    assert(!app_storage_apply_tuning(&tuning));
    assert(memcmp(app_balance_current_tuning(), &before, sizeof(before)) == 0);
    app_control_mode = APP_CONTROL_STOP;
    app_control_request_balance(true);
    assert(!app_storage_apply_tuning(&tuning));
    app_control_request_balance(false);
    tuning.loop[1].ki = NAN;
    assert(!app_storage_apply_tuning(&tuning));
    tuning.loop[1].ki = -1.0f;
    assert(!app_storage_apply_tuning(&tuning));
    assert(memcmp(app_balance_current_tuning(), &before, sizeof(before)) == 0);
    tuning.loop[1].ki = 0.0f;
    assert(app_storage_apply_tuning(&tuning));
    assert(memcmp(app_balance_current_tuning(), &tuning, sizeof(tuning)) == 0);

    /* Editing starts with current default; trim converts degrees to radians.
     * A failed auto-save keeps the draft and page for a later retry. */
    press(DRIVER_KEY_CENTER);
    press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    assert(page == PAGE_CALIBRATION);
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_CALIBRATION && editing && loop_index == 3);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER);
    assert(draft.upright_rad < 0.0f);
    assert(fabsf(draft.upright_rad + 0.001f / DEG_PER_RAD) < 1e-9f);
    fail_erase = true;
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_PARAMS);
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_PARAMS && modified && strcmp(notice, "SAVE FAILED") == 0);
    fail_erase = false;
    app_control_mode = APP_CONTROL_BALANCE;
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_PARAMS && modified);
    app_control_mode = APP_CONTROL_STOP;
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_MENU && !modified && app_storage_active_slot() == 0U);
    press(DRIVER_KEY_CENTER); press(DRIVER_KEY_LEFT);
    assert(erase_count == 2); /* unchanged visit must not wear Flash */
    assert(page == PAGE_MENU && !modified);

    /* Explicit profile management is separate from automatic default save. */
    press(DRIVER_KEY_UP); press(DRIVER_KEY_UP); press(DRIVER_KEY_CENTER);
    assert(page == PAGE_PROFILES);
    press(DRIVER_KEY_CENTER); /* save */
    assert(page == PAGE_SLOTS && !loading_slot);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER); /* backup to slot 2 */
    assert(page == PAGE_PROFILES && erase_count == 3);
    app_balance_tuning_t backup;
    assert(app_storage_read_slot(1U, &backup) && backup.upright_rad < 0);
    tuning = backup;
    tuning.loop[0].kp = 9.0f;
    assert(app_storage_save(0U, &tuning) == APP_STORAGE_OK);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER); /* load */
    assert(page == PAGE_SLOTS && loading_slot);
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER);
    assert(page == PAGE_SLOTS && strcmp(notice, "EMPTY SLOT") == 0);
    assert(applied_speed_kp() == 9.0f);
    press(DRIVER_KEY_UP);
    fail_erase = true;
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_SLOTS && applied_speed_kp() == 9.0f);
    fail_erase = false;
    app_control_mode = APP_CONTROL_BALANCE;
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_SLOTS && applied_speed_kp() == 9.0f);
    app_control_mode = APP_CONTROL_STOP;
    press(DRIVER_KEY_CENTER);
    assert(page == PAGE_PROFILES && applied_speed_kp() == 7.0f);
    assert(app_storage_read_slot(0U, &tuning) && memcmp(&tuning, &backup, sizeof(tuning)) == 0);
    assert(app_storage_read_slot(1U, &tuning) && memcmp(&tuning, &backup, sizeof(tuning)) == 0);
    press(DRIVER_KEY_LEFT);
    assert(page == PAGE_MENU && selection == 0U);

    /* In-flight old-page work and a failed DMA row must converge to the new
     * page, including erasing obsolete text. No refresh-only busy loop. */
    press(DRIVER_KEY_DOWN); press(DRIVER_KEY_DOWN); press(DRIVER_KEY_CENTER);
    assert(page == PAGE_DIAG);
    fail_next = true;
    app_ui_process(test_now);
    app_ui_process(test_now); /* Retire the failure and start backoff. */
    unsigned int failed_sends = sends;
    test_now += 50U;
    app_ui_process(test_now); drain();
    assert(sends == failed_sends); /* Faster snapshots do not shorten retry. */
    test_now += 50U;
    drain();
    for (unsigned int i = 0; i < UI_ROWS; ++i) {
        assert(memcmp(&screen[i], &wanted[i], sizeof(wanted[i])) == 0);
    }
    app_fault_flags = APP_FAULT_IMU_TIMEOUT | APP_FAULT_MOTOR_TIMEOUT |
                      APP_FAULT_MOTOR_ERROR | APP_FAULT_CONTROL;
    test_now += 100; app_ui_process(test_now); drain();
    assert(strstr(screen[13].spans[0].text, "IMU TIMEOUT") && strstr(screen[16].spans[0].text, "CONTROL OUTPUT"));
    char buf[16];
    number(buf, sizeof(buf), -0.0001f, 2); assert(strcmp(buf, "-0.00") == 0);
    number(buf, sizeof(buf), INFINITY, 2); assert(strcmp(buf, "--") == 0);
    number(buf, sizeof(buf), 1e30f, 2); assert(strcmp(buf, "OVR") == 0);
    snapshot.now = 5;
    assert(fresh(true, UINT32_MAX - 4U, 20U));

    /* Reboot always restores default; other slots retain independent copies. */
    driver_comm_command.valid = false;
    app_control_init(); app_storage_init();
    app_storage_get_tuning(&tuning);
    assert(app_storage_active_slot() == 0U && tuning.upright_rad < 0);
    assert(app_storage_read_slot(0U, &tuning) && tuning.loop[0].kp == 7.0f);
    tuning.loop[0].kp = 0.001f;
    assert(app_storage_save(0U, &tuning) == APP_STORAGE_OK);
    app_control_init(); app_storage_init();
    assert(app_storage_active_slot() == 0U);
    assert(!app_storage_read_slot(2U, &tuning));

    /* Every possible interrupted doubleword (payload and commit) must leave
     * the previous snapshot bootable, including all other slots. */
    static uint8_t baseline[2][DRIVER_FLASH_AREA_SIZE];
    memcpy(baseline, flash_data, sizeof(baseline));
    for (int word = 0; word < 44; ++word) {
        memcpy(flash_data, baseline, sizeof(baseline));
        app_control_init(); app_storage_init();
        app_storage_get_tuning(&tuning);
        tuning.loop[0].kp = 15.0f;
        fail_word = word;
        assert(app_storage_save(2U, &tuning) == APP_STORAGE_IO_ERROR);
        fail_word = -1;
        app_control_init(); app_storage_init();
        assert(app_storage_active_slot() == 0U && !app_storage_read_slot(2U, &tuning));
        assert(app_storage_read_slot(1U, &tuning) && tuning.upright_rad < 0);
    }
    memcpy(flash_data, baseline, sizeof(baseline));
    app_control_init(); app_storage_init();
    app_storage_get_tuning(&tuning);
    tuning.loop[0].kp = 19.0f;
    run_during_write = true;
    assert(app_storage_save(2U, &tuning) == APP_STORAGE_OK);
    run_during_write = false;
    driver_comm_command.valid = false;
    app_control_init(); app_storage_init();
    assert(app_storage_active_slot() == 0U && applied_speed_kp() == 19.0f);
    for (unsigned int slot = 3U; slot < APP_STORAGE_SLOTS; ++slot) {
        tuning.loop[0].kp = (float)slot;
        assert(app_storage_save(slot, &tuning) == APP_STORAGE_OK);
    }
    app_control_init(); app_storage_init();
    for (unsigned int slot = 0; slot < APP_STORAGE_SLOTS; ++slot)
        assert(app_storage_read_slot(slot, &tuning));
    assert(applied_speed_kp() == 5.0f);
    /* Corrupt each copy independently: CRC and version checks fall back. */
    memcpy(baseline, flash_data, sizeof(baseline));
    for (unsigned int area = 0; area < 2; ++area) {
        memcpy(flash_data, baseline, sizeof(baseline));
        flash_data[area][20] ^= 1U;
        app_control_init(); app_storage_init();
        assert(app_storage_read_slot(app_storage_active_slot(), &tuning));
        memcpy(flash_data, baseline, sizeof(baseline));
        flash_data[area][4] ^= 0x80U;
        app_control_init(); app_storage_init();
        assert(app_storage_read_slot(app_storage_active_slot(), &tuning));
    }
    memset(flash_data, 0xFF, sizeof(flash_data));
    app_control_init(); app_storage_init();
    assert(applied_speed_kp() == 0.0f && !app_storage_read_slot(0U, &tuning));
    app_fault_flags = APP_FAULT_FALL | APP_FAULT_OVERSPEED | APP_FAULT_ARMING_TIMEOUT;
    go(PAGE_DIAG, 0U); compose();
    assert(strcmp(wanted[13].spans[0].text, "FALL / ARM ANGLE") == 0);
    assert(strcmp(wanted[14].spans[0].text, "WHEEL OVERSPEED") == 0);
    assert(strcmp(wanted[15].spans[0].text, "ARMING TIMEOUT") == 0);
    puts("UI/control regression checks passed");
    if (argc > 1) preview(argv[1]);
    return 0;
}
