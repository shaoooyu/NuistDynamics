#ifndef COMM_POLICY_H
#define COMM_POLICY_H

#include <stdbool.h>
#include "communicationConfig.h"
#include "driver_servo.h"

#define COMM_TIMEOUT_MS 200U
#define COMM_PWM_MIN_US DRIVER_SERVO_MIN_PULSE_US
#define COMM_PWM_CENTER_US DRIVER_SERVO_CENTER_PULSE_US
#define COMM_PWM_MAX_US DRIVER_SERVO_MAX_PULSE_US
#define COMM_RX_CAPACITY \
    ((COMM_COMMAND_FRAME_SIZE > COMM_DIAG_FRAME_SIZE ? \
      COMM_COMMAND_FRAME_SIZE : COMM_DIAG_FRAME_SIZE) + 1U)

/* speed 为电机轴整数 rpm；run 是新鲜、合法、非零速度请求的本地派生位。
 * 零速/超时不会隐式启动电机；已运行的 SPI 速度会话转为零速控制。 */
typedef struct {
    bool run;
    float steering_rad;
    float rear_motor_speed_rpm;
    uint32_t timestamp_ms;
    bool valid; /* 收到过完整校验正确的 A5 帧，且年龄小于 200 ms。 */
    bool speed_valid; /* valid 且轴转速严格位于现有后轮限速内。 */
    int32_t raw_speed; /* 线协议原值，单位为电机轴 rpm；诊断保留越界值。 */
    uint16_t pwm_us; /* 最近协议有效帧的原始PWM，包括越界值。 */
    bool steering_valid; /* 新鲜且实测1000~1860us，范围引用共享标定。 */
} driver_comm_command_t;

typedef struct {
    CommunicationCommand raw;
    uint32_t timestamp_ms;
    uint32_t valid_frames;
    uint32_t length_errors;
    uint32_t header_errors;
    uint32_t checksum_errors;
    uint32_t hardware_errors;
    bool received;
} comm_policy_t;

typedef struct {
    driver_comm_command_t command;
    bool raw_fresh;
    bool pwm_valid;
    bool buzzer_requested;
    float requested_steering_rad;
} comm_policy_snapshot_t;

/* 只允许 NSS 事务结束调用；硬件错优先于长度/codec，坏帧不续命。 */
void comm_policy_receive(comm_policy_t *state, const uint8_t *frame,
                         size_t size, bool hardware_error, uint32_t now_ms);
bool comm_policy_fresh(const comm_policy_t *state, uint32_t now_ms);
void comm_policy_command(const comm_policy_t *state, uint32_t now_ms,
                         driver_comm_command_t *command);
void comm_policy_snapshot(const comm_policy_t *state, uint32_t now_ms,
                          comm_policy_snapshot_t *snapshot);

#endif
