#include "driver_servo.h"

#include "tim.h"

static bool initialized;

bool driver_servo_init(void)
{
    initialized = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK;
    /* Add the angle-to-pulse calibration here later. */
    return initialized;
}

bool driver_servo_set_angle(float angle_rad)
{
    (void)angle_rad;
    /* Write the calibrated TIM2 compare value here later. */
    return initialized;
}
