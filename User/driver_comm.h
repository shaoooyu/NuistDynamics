#ifndef DRIVER_COMM_H
#define DRIVER_COMM_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool run;
    float steering_rad;
    float rear_motor_speed_rpm;
    /* Local receive time, not a field supplied by RK3588. */
    uint32_t timestamp_ms;
    bool valid;
} driver_comm_command_t;

typedef struct {
    bool run;
    float roll_rad;
    float reaction_wheel_speed_rpm;
    float rear_motor_speed_rpm;
    float reaction_wheel_torque_nm;
    uint32_t fault_flags;
    uint8_t mode;
} driver_comm_status_t;

extern volatile driver_comm_command_t driver_comm_command;
extern volatile driver_comm_status_t driver_comm_status;

/* Owns SPI1 slave communication with RK3588 only.
 * Commands contain run, steering and speed; no target roll angle.
 * Structures are local data models, not wire-format packets.
 * Currently a stub: init clears local data and returns true, with no SPI I/O. */
bool driver_comm_init(void);
/* Main-loop entry reserved for protocol processing; currently does nothing. */
void driver_comm_process(void);
/* The protocol implementation will publish driver_comm_command after a valid
 * frame and send driver_comm_status to RK3588. */

#endif
