#ifndef DRIVER_MOTOR_H
#define DRIVER_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DRIVER_MOTOR_REACTION_WHEEL = 0,
    DRIVER_MOTOR_REAR_WHEEL,
    DRIVER_MOTOR_COUNT
} driver_motor_id_t;

typedef struct {
    uint32_t command_can_id;
    uint32_t feedback_can_id;
} driver_motor_config_t;

typedef struct {
    float speed_rpm;
    bool enabled;
    bool fault;
    uint32_t timestamp_ms;
    bool valid;
} driver_motor_feedback_t;

extern volatile driver_motor_feedback_t
    driver_motor_feedback[DRIVER_MOTOR_COUNT];

/* Owns FDCAN1 and both FOC protocols. Config array is indexed by motor ID.
 * CAN IDs and command units must be confirmed against the actual FOCs. */
bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT]);
/* FDCAN receive callbacks will update driver_motor_feedback. */
bool driver_motor_enable(driver_motor_id_t id, bool enable);
/* Reaction wheel uses torque control; rear wheel uses FOC speed control.
 * Speed commands and feedback are motor-shaft rpm. */
bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm);
bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm);

#endif
