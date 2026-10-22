#include "app_fault.h"
#include "config.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include <math.h>

volatile uint32_t app_fault_flags;

void app_fault_clear(void)
{
    app_fault_flags = APP_FAULT_NONE;
}

void app_fault_raise(uint32_t faults)
{
    app_fault_flags |= faults;
}

bool app_fault_reaction_wheel_ready(uint32_t now_ms)
{
    const volatile driver_motor_feedback_t *motor =
        &driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL];
    return motor->valid && !motor->fault && motor->enabled &&
           (uint32_t)(now_ms - motor->timestamp_ms) <= MOTOR_TIMEOUT_MS;
}

uint32_t app_fault_check(uint32_t now_ms, bool require_motor_ready)
{
    if (!driver_imu_data.valid ||
        (uint32_t)(now_ms - driver_imu_data.timestamp_ms) > IMU_TIMEOUT_MS) {
        return APP_FAULT_IMU_TIMEOUT;
    }
    if (driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].fault) {
        return APP_FAULT_MOTOR_ERROR;
    }
    if (require_motor_ready && !app_fault_reaction_wheel_ready(now_ms)) {
        return APP_FAULT_MOTOR_TIMEOUT;
    }
    return APP_FAULT_NONE;
}

uint32_t app_fault_check_torque(float torque_nm)
{
    return isfinite(torque_nm) ? APP_FAULT_NONE : APP_FAULT_CONTROL;
}
