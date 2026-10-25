#ifndef DRIVER_SERVO_H
#define DRIVER_SERVO_H

#include <stdbool.h>

/* Owns TIM2_CH1 PWM. */
#define DRIVER_SERVO_MIN_PULSE_US       500U
#define DRIVER_SERVO_CENTER_PULSE_US   1500U
#define DRIVER_SERVO_MAX_PULSE_US     2500U

bool driver_servo_init(void);
/* Theoretical servo shaft angle in radians, relative to center.
 * Assumes -pi/2 .. +pi/2 maps to 500 .. 2500 us; positive increases pulse width.
 * No bicycle linkage conversion. Output is clamped to the pulse range. */
bool driver_servo_set_angle(float angle_rad);

#endif
