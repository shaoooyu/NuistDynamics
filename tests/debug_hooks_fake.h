#ifndef DEBUG_HOOKS_FAKE_H
#define DEBUG_HOOKS_FAKE_H
#include "app_debug.h"
#include "driver_motor.h"
#ifndef TEST_REAL_DRIVER
static bool fake_rear_stopped = true, fake_rear_prepared = true, fake_rear_busy;
#endif
static uint32_t observed_fault, observed_mode_from, observed_mode_to;
static unsigned observed_motor_stops;
void app_debug_mode_changed(uint32_t from, uint32_t to) { observed_mode_from = from; observed_mode_to = to; }
void app_debug_fault(uint32_t faults) { observed_fault = faults; }
void app_debug_motor_stop(void) { ++observed_motor_stops; }
#ifndef TEST_REAL_DRIVER
bool driver_motor_stopped_for(driver_motor_id_t id)
{ return id == DRIVER_MOTOR_REAR_WHEEL ? fake_rear_stopped : driver_motor_stopped(); }
bool driver_motor_prepared_for(driver_motor_id_t id)
{ return id == DRIVER_MOTOR_REAR_WHEEL ? fake_rear_stopped && fake_rear_prepared : driver_motor_prepared(); }
bool driver_motor_busy_for(driver_motor_id_t id)
{ return id == DRIVER_MOTOR_REAR_WHEEL ? fake_rear_busy : driver_motor_busy(); }
bool driver_motor_present_for(driver_motor_id_t id) { (void)id; return true; }
bool driver_motor_prepare_for(driver_motor_id_t id)
{
    if (id != DRIVER_MOTOR_REAR_WHEEL) return driver_motor_prepare();
    if (!fake_rear_stopped || !fake_rear_prepared) return false;
    fake_rear_busy = true; return true;
}
bool driver_motor_clear_fault_for(driver_motor_id_t id)
{ (void)id; fake_rear_busy = true; return true; }
void driver_motor_get_diag_for(driver_motor_id_t id, driver_motor_diag_t *diag)
{ (void)id; driver_motor_get_diag(diag); }
#endif
static app_debug_source_t observed_source;
static app_debug_operation_t observed_operation;
static app_control_request_result_t observed_request;
void app_debug_control_request(app_debug_operation_t op, app_debug_source_t source,
    uint32_t id, app_control_request_result_t result) { (void)id; observed_operation = op; observed_request = result; observed_source = source; }
#endif
