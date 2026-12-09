#ifndef MOTOR_BRAKE_FAKE_H
#define MOTOR_BRAKE_FAKE_H
#include "driver_motor.h"
#ifndef TEST_REAL_DRIVER
static bool fake_fault_brake_accept;
bool driver_motor_brake_after_overspeed(void) { return fake_fault_brake_accept; }
static unsigned fake_brake_calls;
bool driver_motor_brake(void) {
    ++fake_brake_calls;
    return driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, false);
}
#endif
#endif
