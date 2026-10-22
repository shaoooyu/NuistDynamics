#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_CONTROL_STOP = 0,
    APP_CONTROL_ARMING,
    APP_CONTROL_BALANCE,
    APP_CONTROL_FAULT
} app_control_mode_t;

extern volatile app_control_mode_t app_control_mode;
/* Last commanded reaction-wheel torque, not measured torque. */
extern volatile float app_control_torque_nm;

void app_control_init(void);
/* Main-loop request, independent of host/rear-wheel commands. Starts are
 * rejected during parameter updates or faults. A stop is always accepted. */
void app_control_request_balance(bool enable);
bool app_control_balance_requested(void);
/* Main-loop only, after withdrawing the start request. Does not auto-start. */
bool app_control_clear_fault(void);

/* Main-loop parameter-update guard used by app_storage: verify STOP with no
 * start request, submit balance shutdown, and inhibit starts/control ticks.
 * A true return must be paired with end, including on Flash errors.
 * Interrupts remain enabled. This module does not own parameters or Flash. */
bool app_control_begin_parameter_update(void);
void app_control_end_parameter_update(void);

void app_control_publish_status(void);
/* TIM7, every CONTROL_PERIOD_MS (currently 2 ms). */
void app_control_tick(void);

#endif
