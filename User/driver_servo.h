#ifndef DRIVER_SERVO_H
#define DRIVER_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#include "communicationConfig.h"

/* TIM2_CH1；2026-11-06实车新测：1000..1860us，中位1430us。
 * 唯一来源为共享头；Git merge不可用旧车型/出厂行程覆盖本次实测值。 */
#define DRIVER_SERVO_MIN_PULSE_US    COMM_SERVO_MIN_PULSE_US
#define DRIVER_SERVO_CENTER_PULSE_US COMM_SERVO_CENTER_PULSE_US
#define DRIVER_SERVO_MAX_PULSE_US    COMM_SERVO_MAX_PULSE_US

bool driver_servo_init(void);
/* 只读软件初始化状态，不启动PWM、不写定时器。 */
bool driver_servo_is_initialized(void);
/* 仅接受本次实测1000~1860us；未初始化或越界返回false且不改CCR。 */
bool driver_servo_set_pulse_us(uint16_t pulse_us);
/* 兼容旧API：将归一化的-pi/2..+pi/2映射到实测安全范围1000..1860us，
 * 零值为1430us；不代表真实舵机/车轮角度，实际转角和左右方向尚未标定。
 * 正值增大脉宽，输出限幅；生产SPI控制直接使用脉宽API。 */
bool driver_servo_set_angle(float angle_rad);

#endif
