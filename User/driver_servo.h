#ifndef DRIVER_SERVO_H
#define DRIVER_SERVO_H

#include <stdbool.h>

/* Owns TIM2_CH1 PWM. Angle is radians; positive direction is left. */
bool driver_servo_init(void);
bool driver_servo_set_angle(float angle_rad);

#endif
