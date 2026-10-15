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

typedef enum {
    APP_CONTROL_FAULT_NONE = 0U,
    APP_CONTROL_FAULT_IMU_TIMEOUT = 1U << 0,
    APP_CONTROL_FAULT_MOTOR_TIMEOUT = 1U << 1,
    APP_CONTROL_FAULT_MOTOR_ERROR = 1U << 2,
    APP_CONTROL_FAULT_COMMAND_TIMEOUT = 1U << 3,
    APP_CONTROL_FAULT_CONTROL = 1U << 4
} app_control_fault_t;

/* Application state for UI, telemetry and debugging. Sensor and motor data
 * remain in their driver-owned globals. */
extern volatile app_control_mode_t app_control_mode;
extern volatile uint32_t app_control_fault_flags;
/* Last commanded reaction-wheel torque, not measured motor torque. */
extern volatile float app_control_torque_nm;

/* Owns vehicle run permission, protection and all actuator outputs.
 * Owns the local upright reference; app_balance only calculates torque. */
void app_control_init(void);
/* Main loop: publish the status snapshot for communication. It does not
 * advance the state machine or write actuator commands. */
void app_control_publish_status(void);
/* TIM7 1 kHz: sole owner of vehicle state transitions, timeout/protection
 * checks, balance calculation, rear-wheel speed and steering outputs. */
void app_control_tick(void);

#endif
