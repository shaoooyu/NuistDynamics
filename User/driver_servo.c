#include "driver_servo.h"

#include "tim.h"
#include <math.h>

_Static_assert(DRIVER_SERVO_MIN_PULSE_US < DRIVER_SERVO_CENTER_PULSE_US &&
               DRIVER_SERVO_CENTER_PULSE_US < DRIVER_SERVO_MAX_PULSE_US,
               "实测舵机标定必须满足MIN<CENTER<MAX，merge时禁止破坏范围");

static bool initialized;

bool driver_servo_init(void)
{
    initialized = false;
    /* 先写中心并装载预装寄存器，再启动输出，避免首周期沿用零脉宽。 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, DRIVER_SERVO_CENTER_PULSE_US);
    htim2.Instance->EGR = TIM_EGR_UG;
    initialized = HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) == HAL_OK;
    return initialized;
}

bool driver_servo_is_initialized(void)
{
    return initialized;
}

bool driver_servo_set_pulse_us(uint16_t pulse_us)
{
    if (!initialized || pulse_us < DRIVER_SERVO_MIN_PULSE_US ||
        pulse_us > DRIVER_SERVO_MAX_PULSE_US) {
        return false;
    }
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_us);
    return true;
}

bool driver_servo_set_angle(float angle_rad)
{
    float pulse_us;

    if (!initialized || !isfinite(angle_rad)) {
        return false;
    }

    /* 2026-11-06实测安全脉宽范围；保留旧归一化角度API，不声称物理180度。 */
    pulse_us = (float)DRIVER_SERVO_CENTER_PULSE_US +
               angle_rad * ((float)(DRIVER_SERVO_MAX_PULSE_US -
                                    DRIVER_SERVO_MIN_PULSE_US) /
                            3.14159265359f);

    if (pulse_us > (float)DRIVER_SERVO_MAX_PULSE_US) {
        pulse_us = (float)DRIVER_SERVO_MAX_PULSE_US;
    } else if (pulse_us < (float)DRIVER_SERVO_MIN_PULSE_US) {
        pulse_us = (float)DRIVER_SERVO_MIN_PULSE_US;
    }

    return driver_servo_set_pulse_us((uint16_t)(pulse_us + 0.5f));
}
