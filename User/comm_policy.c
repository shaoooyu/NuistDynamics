#include "comm_policy.h"

void comm_policy_receive(comm_policy_t *state, const uint8_t *frame,
                         size_t size, bool hardware_error, uint32_t now_ms)
{
    CommunicationCommand raw;
    if (hardware_error) {
        ++state->hardware_errors;
        return;
    }
    CommunicationResult result = communication_decode_command(frame, size, &raw);
    if (result == COMM_RESULT_INVALID_LENGTH) ++state->length_errors;
    else if (result == COMM_RESULT_INVALID_HEADER) ++state->header_errors;
    else if (result == COMM_RESULT_INVALID_CHECKSUM) ++state->checksum_errors;
    if (result != COMM_RESULT_OK) return;
    state->raw = raw;
    state->timestamp_ms = now_ms;
    state->received = true;
    ++state->valid_frames;
}

bool comm_policy_fresh(const comm_policy_t *state, uint32_t now_ms)
{
    return state->received && (uint32_t)(now_ms - state->timestamp_ms) < COMM_TIMEOUT_MS;
}

void comm_policy_command(const comm_policy_t *state, uint32_t now_ms,
                         driver_comm_command_t *command)
{
    *command = (driver_comm_command_t){0};
    /* 只发布原值和独立转向有效位，不伪造wire run或速度单位。 */
    if (state->received) {
        command->raw_speed = state->raw.speed;
        command->pwm_us = state->raw.pwm;
        command->timestamp_ms = state->timestamp_ms;
        command->steering_valid = comm_policy_fresh(state, now_ms) &&
            command->pwm_us >= COMM_PWM_MIN_US && command->pwm_us <= COMM_PWM_MAX_US;
    }
}

void comm_policy_snapshot(const comm_policy_t *state, uint32_t now_ms,
                          comm_policy_snapshot_t *snapshot)
{
    *snapshot = (comm_policy_snapshot_t){0};
    comm_policy_command(state, now_ms, &snapshot->command);
    snapshot->raw_fresh = comm_policy_fresh(state, now_ms);
    snapshot->pwm_valid = state->received && state->raw.pwm >= COMM_PWM_MIN_US &&
                          state->raw.pwm <= COMM_PWM_MAX_US;
    snapshot->buzzer_requested = snapshot->raw_fresh &&
                                 (state->raw.flag & COMM_FLAG_BUZZER) != 0U;
    if (snapshot->raw_fresh && snapshot->pwm_valid) {
        snapshot->requested_steering_rad =
            ((float)state->raw.pwm - (float)COMM_PWM_CENTER_US) *
            (3.14159265359f / (float)(COMM_PWM_MAX_US - COMM_PWM_MIN_US));
    }
    /* 浮点值只是兼容旧API的归一化转角，非实测物理角度；实际执行直接使用pwm_us和steering_valid。
     * 旧执行字段保持零，接收帧绝不启动后轮或平衡轮。 */
}
