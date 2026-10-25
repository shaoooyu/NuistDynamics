#include "driver_servo.h"

#include "tim.h"

static bool initialized;

bool driver_servo_init(void)
{
    initialized = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK;

    if (initialized) {
        /* TIM2 counts in microseconds, so 1500 is the electrical midpoint. */
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,
                              DRIVER_SERVO_CENTER_PULSE_US);
    }

    return initialized;
}

bool driver_servo_set_angle(float angle_rad)
{
    float pulse_us;

    if (!initialized || angle_rad != angle_rad) {
        return false;
    }

    /* Theoretical 180-degree travel: 2000 us / pi radians. */
    pulse_us = (float)DRIVER_SERVO_CENTER_PULSE_US +
               angle_rad * ((float)(DRIVER_SERVO_MAX_PULSE_US -
                                    DRIVER_SERVO_MIN_PULSE_US) /
                            3.14159265359f);

    if (pulse_us > (float)DRIVER_SERVO_MAX_PULSE_US) {
        pulse_us = (float)DRIVER_SERVO_MAX_PULSE_US;
    } else if (pulse_us < (float)DRIVER_SERVO_MIN_PULSE_US) {
        pulse_us = (float)DRIVER_SERVO_MIN_PULSE_US;
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)(pulse_us + 0.5f));
    return initialized;
}
