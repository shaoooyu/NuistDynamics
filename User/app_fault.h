#ifndef APP_FAULT_H
#define APP_FAULT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_FAULT_NONE = 0U,
    APP_FAULT_IMU_TIMEOUT = 1U << 0,
    APP_FAULT_MOTOR_TIMEOUT = 1U << 1,
    APP_FAULT_MOTOR_ERROR = 1U << 2,
    APP_FAULT_CONTROL = 1U << 3,
    APP_FAULT_FALL = 1U << 4,
    APP_FAULT_OVERSPEED = 1U << 5,
    APP_FAULT_ARMING_TIMEOUT = 1U << 6
} app_fault_t;

/* Latched faults for UI/telemetry. Only the control owner may raise/clear. */
extern volatile uint32_t app_fault_flags;
void app_fault_clear(void);
void app_fault_raise(uint32_t faults);

/* ARMING checks IMU and explicit motor faults but permits pending feedback.
 * BALANCE additionally requires fresh, enabled reaction-wheel feedback.
 * Rear-wheel/host availability never faults the local balance controller. */
uint32_t app_fault_check(uint32_t now_ms, bool require_motor_ready);
bool app_fault_reaction_wheel_ready(uint32_t now_ms);
bool app_fault_motor_feedback_fresh(uint32_t now_ms);
uint32_t app_fault_check_torque(float torque_nm);

#endif
