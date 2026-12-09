/* Exercise the home controls independently of unrelated menu coverage. */
#define main full_ui_regression_main
#include "test_ui_refactor.c"
#undef main
int main(void) {
    memset(flash_data, 255, sizeof(flash_data));
    check_local_balance_button();
    app_control_init(); app_ui_init();
    app_control_mode = APP_CONTROL_FAULT;
    app_fault_flags = APP_FAULT_OVERSPEED;
    fake_fault_brake_accept = true;
    press(DRIVER_KEY_CENTER);
    assert(app_control_mode == APP_CONTROL_FAULT && !app_control_balance_requested());
    assert(notice && !strcmp(notice, "FLYWHEEL BRAKING"));
    press(DRIVER_KEY_CENTER_LONG);
    assert(!app_control_balance_requested());
    fake_fault_brake_accept = false;
    press(DRIVER_KEY_CENTER);
    assert(app_control_mode == APP_CONTROL_STOP && !app_fault_flags);
    assert(!app_control_balance_requested());
    puts("Home center button: brake requests and hold-to-start interlocks PASS");
    return 0;
}
