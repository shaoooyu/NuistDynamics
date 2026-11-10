#include "app_fault.h"
#include "app_balance.h"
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

bool app_fault_motor_feedback_fresh(uint32_t now_ms)
{
    const volatile driver_motor_feedback_t *motor =
        &driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL];
    return motor->valid &&
           (uint32_t)(now_ms - motor->timestamp_ms) <= MOTOR_TIMEOUT_MS;
}

bool app_fault_reaction_wheel_ready(uint32_t now_ms)
{
    return app_fault_motor_feedback_fresh(now_ms) &&
           !driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].fault &&
           driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].enabled;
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
    float roll = driver_imu_data.roll_rad;
    float rate = driver_imu_data.roll_rate_rad_s;
    float trim = app_balance_current_tuning()->upright_rad;
    if (!isfinite(roll) || !isfinite(rate) || !isfinite(trim)) {
        return APP_FAULT_CONTROL;
    }
    float roll_limit = require_motor_ready ? BALANCE_FALL_ROLL_RAD : BALANCE_ARM_ROLL_RAD;
    if (fabsf(roll - trim) >= roll_limit) return APP_FAULT_FALL;
    if (app_fault_motor_feedback_fresh(now_ms)) {
        float speed = driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL].speed_rpm;
        if (!isfinite(speed)) return APP_FAULT_CONTROL;
        float speed_limit = require_motor_ready ? app_balance_current_tuning()->wheel_limit_rpm : fminf(WHEEL_ARM_SPEED_RPM,app_balance_current_tuning()->wheel_limit_rpm);
        if (fabsf(speed) >= speed_limit) return APP_FAULT_OVERSPEED;
    }
    return APP_FAULT_NONE;
}

uint32_t app_fault_check_torque(float torque_nm)
{
    return isfinite(torque_nm) ? APP_FAULT_NONE : APP_FAULT_CONTROL;
}
