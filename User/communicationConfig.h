#ifndef DYNAMICS_COMMUNICATION_CONFIG_H
#define DYNAMICS_COMMUNICATION_CONFIG_H

/* Shared RK3588/STM32 wire contract. C99/C++11 or newer; no platform SDK.
 * Keep this file identical on both ends. Never transmit struct memory.
 * Wire format is unchanged: A5 + 8-byte little-endian payload + payload XOR.
 */
#include <stddef.h>
#include <stdint.h>

#define COMM_SPI_MODE 0U
#define COMM_SPI_CPOL 0U
#define COMM_SPI_CPHA 0U
#define COMM_SPI_MSB_FIRST 1U
#define COMM_SPI_CS_ACTIVE_LOW 1U
#define COMM_SPI_BITS_PER_WORD 8U
#define COMM_SPI_DEFAULT_SPEED_HZ 100000UL
#define COMM_SPI_IDLE_TX_BYTE 0x00U

#define COMM_FRAME_HEAD 0xA5U
#define COMM_HEAD_OFFSET 0U
#define COMM_PAYLOAD_OFFSET 1U
#define COMM_SPEED_OFFSET 1U
#define COMM_PWM_OFFSET 5U
#define COMM_FLAGS_OFFSET 7U
#define COMM_CHECKSUM_OFFSET 9U
#define COMM_COMMAND_PAYLOAD_SIZE 8U
#define COMM_COMMAND_FRAME_SIZE 10U
#define COMM_TRANSFER_SIZE COMM_COMMAND_FRAME_SIZE
#define COMM_FLAG_BUZZER 0x0001U
#define COMM_FLAG_KNOWN_MASK COMM_FLAG_BUZZER

/* Shared servo calibration in us: safe range 1000..1860.
 * Keep the latest local center of 1450. Physical angle/direction is uncalibrated. */
#define COMM_SERVO_MIN_PULSE_US    1000U
#define COMM_SERVO_CENTER_PULSE_US 1450U
#define COMM_SERVO_MAX_PULSE_US    1860U

/* NuistDynamics speed is signed motor-shaft rpm (not road speed or rpm_x10).
 * Zero requests active zero-speed control for an already running rear session.
 * STM32 applies its existing speed limit and a 200 ms valid-command watchdog.
 * PWM is in us; actuator limits are enforced by vehicle control, not this codec.
 * Flags other than bit 0 are reserved; send zero and ignore on reception.
 * Initialize with {0} in C or {} in C++ before assigning fields.
 */
typedef struct CommunicationCommand {
    int32_t speed;
    uint16_t pwm;
    uint16_t flag;
} CommunicationCommand;

/* Source compatibility for the existing RK3588 application. */
typedef CommunicationCommand CommunicationLowerType;

typedef enum CommunicationResult {
    COMM_RESULT_OK = 0,
    COMM_RESULT_INVALID_ARGUMENT = -1,
    COMM_RESULT_INVALID_LENGTH = -2,
    COMM_RESULT_INVALID_HEADER = -3,
    COMM_RESULT_INVALID_CHECKSUM = -4
} CommunicationResult;

/* Low-level helpers require valid pointers covering the specified bytes. */
static inline uint8_t communication_xor_checksum(const uint8_t* data, size_t size) {
    uint8_t result = 0;
    size_t index;
    for (index = 0; index < size; ++index) {
        result ^= data[index];
    }
    return result;
}

static inline void communication_write_u16_le(uint8_t* destination, uint16_t value) {
    destination[0] = (uint8_t)(value & 0xFFU);
    destination[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static inline void communication_write_i32_le(uint8_t* destination, int32_t value) {
    const uint32_t bits = (uint32_t)value;
    destination[0] = (uint8_t)(bits & 0xFFU);
    destination[1] = (uint8_t)((bits >> 8U) & 0xFFU);
    destination[2] = (uint8_t)((bits >> 16U) & 0xFFU);
    destination[3] = (uint8_t)((bits >> 24U) & 0xFFU);
}

static inline uint16_t communication_read_u16_le(const uint8_t* source) {
    return (uint16_t)((uint16_t)source[0] | ((uint16_t)source[1] << 8U));
}

static inline int32_t communication_read_i32_le(const uint8_t* source) {
    const uint32_t bits = (uint32_t)source[0] |
                          ((uint32_t)source[1] << 8U) |
                          ((uint32_t)source[2] << 16U) |
                          ((uint32_t)source[3] << 24U);
    /* Avoid implementation-defined out-of-range unsigned-to-signed casts.
     * This also handles INT32_MIN without signed overflow.
     */
    if (bits <= (uint32_t)INT32_MAX) {
        return (int32_t)bits;
    }
    return -INT32_C(1) - (int32_t)(UINT32_MAX - bits);
}

/* Exact frame size required. On error the destination remains unchanged.
 * Command and frame storage must not overlap.
 */
static inline CommunicationResult communication_encode_command(
    const CommunicationCommand* command, uint8_t* frame, size_t size) {
    if (command == NULL || frame == NULL) {
        return COMM_RESULT_INVALID_ARGUMENT;
    }
    if (size != COMM_COMMAND_FRAME_SIZE) {
        return COMM_RESULT_INVALID_LENGTH;
    }
    frame[COMM_HEAD_OFFSET] = COMM_FRAME_HEAD;
    communication_write_i32_le(frame + COMM_SPEED_OFFSET, command->speed);
    communication_write_u16_le(frame + COMM_PWM_OFFSET, command->pwm);
    communication_write_u16_le(frame + COMM_FLAGS_OFFSET, command->flag);
    frame[COMM_CHECKSUM_OFFSET] = communication_xor_checksum(
        frame + COMM_PAYLOAD_OFFSET, COMM_COMMAND_PAYLOAD_SIZE);
    return COMM_RESULT_OK;
}

/* Validates framing/checksum only, not actuator safety limits. Invalid input
 * never modifies *command. Call only on a stable, complete transaction buffer.
 */
static inline CommunicationResult communication_decode_command(
    const uint8_t* frame, size_t size, CommunicationCommand* command) {
    CommunicationCommand decoded;
    if (frame == NULL || command == NULL) {
        return COMM_RESULT_INVALID_ARGUMENT;
    }
    if (size != COMM_COMMAND_FRAME_SIZE) {
        return COMM_RESULT_INVALID_LENGTH;
    }
    if (frame[COMM_HEAD_OFFSET] != COMM_FRAME_HEAD) {
        return COMM_RESULT_INVALID_HEADER;
    }
    if (frame[COMM_CHECKSUM_OFFSET] != communication_xor_checksum(
            frame + COMM_PAYLOAD_OFFSET, COMM_COMMAND_PAYLOAD_SIZE)) {
        return COMM_RESULT_INVALID_CHECKSUM;
    }
    decoded.speed = communication_read_i32_le(frame + COMM_SPEED_OFFSET);
    decoded.pwm = communication_read_u16_le(frame + COMM_PWM_OFFSET);
    decoded.flag = communication_read_u16_le(frame + COMM_FLAGS_OFFSET);
    *command = decoded;
    return COMM_RESULT_OK;
}

#ifdef __cplusplus
#include <array>
#include <cstddef>
#include <cstdint>

/* C++ compatibility facade; all protocol logic above is shared with C. */
namespace communication_protocol {
constexpr std::uint8_t kFrameHead = COMM_FRAME_HEAD;
constexpr std::size_t kCommandPayloadSize = COMM_COMMAND_PAYLOAD_SIZE;
constexpr std::size_t kCommandFrameSize = COMM_COMMAND_FRAME_SIZE;
constexpr std::size_t kTransferSize = COMM_TRANSFER_SIZE;
constexpr unsigned int kMode = COMM_SPI_MODE;
constexpr std::uint8_t kBitsPerWord = COMM_SPI_BITS_PER_WORD;
constexpr std::uint32_t kDefaultSpeedHz = COMM_SPI_DEFAULT_SPEED_HZ;
using TransferFrame = std::array<std::uint8_t, kTransferSize>;

inline std::uint8_t xorChecksum(const std::uint8_t* data, std::size_t size) {
    return communication_xor_checksum(data, size);
}
inline void writeU16Le(std::uint8_t* destination, std::uint16_t value) {
    communication_write_u16_le(destination, value);
}
inline void writeI32Le(std::uint8_t* destination, std::int32_t value) {
    communication_write_i32_le(destination, value);
}
inline TransferFrame encodeCommand(const CommunicationCommand& command) {
    TransferFrame frame{};
    (void)communication_encode_command(&command, frame.data(), frame.size());
    return frame;
}
inline CommunicationResult decodeCommand(const TransferFrame& frame,
                                         CommunicationCommand& command) {
    return communication_decode_command(frame.data(), frame.size(), &command);
}
}  // namespace communication_protocol
#endif

/* 独立诊断扩展：保持上方A5协议和接口原样。多字节字段均为小端。
 * D6查询N只采样，不执行命令、不刷新A5时间戳；D7在下一NSS事务N+1返回。
 * 每个回复仅供紧随查询的一个事务使用，其后无新查询则发送全零。
 * 上位机必须校验完整64字节D7、版本、校验和，并匹配先前随机nonce；
 * 首次/全零/短读/旧nonce回复不是成功。建议NSS高间隔至少1ms。
 * 读取事务MOSI仍发送有效D6查询（流水读取上一回复），不用全零dummy；
 * 全零64字节MOSI不属于合法查询，会计入diag_errors。
 * 校验：字节63 = XOR(字节1..62)，不包含头和校验字节。
 */
#define COMM_DIAG_QUERY_HEAD 0xD6U
#define COMM_DIAG_REPLY_HEAD 0xD7U
#define COMM_DIAG_VERSION 1U
#define COMM_DIAG_FRAME_SIZE 64U
#define COMM_DIAG_PAYLOAD_OFFSET 1U
#define COMM_DIAG_PAYLOAD_SIZE 62U
#define COMM_DIAG_CHECKSUM_OFFSET 63U

typedef enum CommunicationDiagOffset {
    COMM_DIAG_HEAD_OFFSET = 0,
    COMM_DIAG_VERSION_OFFSET = 1,
    COMM_DIAG_NONCE_OFFSET = 2,              /* u32；查询6..62必须为零。 */
    COMM_DIAG_VALID_FRAMES_OFFSET = 6,       /* u32，正式A5接收计数。 */
    COMM_DIAG_RAW_SPEED_OFFSET = 10,         /* i32，原始电机轴 rpm。 */
    COMM_DIAG_PWM_OFFSET = 14,               /* u16，最近A5原值。 */
    COMM_DIAG_FLAGS_OFFSET = 16,             /* u16，最近A5原值。 */
    COMM_DIAG_COMMAND_TIMESTAMP_OFFSET = 18, /* u32，本地A5接收时间。 */
    COMM_DIAG_CAPTURE_NOW_OFFSET = 22,       /* u32，查询收尾快照时间。 */
    COMM_DIAG_LENGTH_ERRORS_OFFSET = 26,     /* u32，A5错误计数。 */
    COMM_DIAG_HEADER_ERRORS_OFFSET = 30,     /* u32，A5错误计数。 */
    COMM_DIAG_CHECKSUM_ERRORS_OFFSET = 34,   /* u32，A5错误计数。 */
    COMM_DIAG_HARDWARE_ERRORS_OFFSET = 38,   /* u32，A5事务硬件错误计数。 */
    COMM_DIAG_TRANSPORT_ERRORS_OFFSET = 42,  /* u32，见下方聚合定义。 */
    COMM_DIAG_TIM2_PSC_OFFSET = 46,          /* u16，硬件PSC宽度为16位。 */
    COMM_DIAG_TIM2_ARR_OFFSET = 48,          /* u32。 */
    COMM_DIAG_TIM2_CCR1_OFFSET = 52,         /* u32，请求/预装值，非机械位置。 */
    COMM_DIAG_FAULT_FLAGS_OFFSET = 56,       /* u32，app_fault_flags。 */
    COMM_DIAG_STATE_OFFSET = 60,             /* u8，CommunicationDiagState。 */
    COMM_DIAG_CONTROL_MODE_OFFSET = 61,      /* u8，app_control_mode原值。 */
    COMM_DIAG_RESERVED_OFFSET = 62           /* u8，必须为零。 */
} CommunicationDiagOffset;

typedef enum CommunicationDiagState {
    COMM_DIAG_STATE_TIM2_CEN = 1U << 0,
    COMM_DIAG_STATE_TIM2_CC1E = 1U << 1,
    COMM_DIAG_STATE_SERVO_INITIALIZED = 1U << 2,
    COMM_DIAG_STATE_PWM_IN_RANGE = 1U << 3,   /* 收到过A5且在COMM_SERVO_MIN/MAX_PULSE_US实测范围内。 */
    COMM_DIAG_STATE_COMMAND_FRESH = 1U << 4,  /* 收到过A5且age < 200ms。 */
    COMM_DIAG_STATE_COMMAND_RECEIVED = 1U << 5
} CommunicationDiagState;

typedef enum CommunicationDiagResult {
    COMM_DIAG_RESULT_OK = 0,
    COMM_DIAG_RESULT_INVALID_ARGUMENT = -1,
    COMM_DIAG_RESULT_INVALID_LENGTH = -2,
    COMM_DIAG_RESULT_INVALID_HEADER = -3,
    COMM_DIAG_RESULT_INVALID_CHECKSUM = -4,
    COMM_DIAG_RESULT_INVALID_VERSION = -5,
    COMM_DIAG_RESULT_INVALID_RESERVED = -6
} CommunicationDiagResult;

typedef struct CommunicationDiagQuery {
    uint32_t nonce;
} CommunicationDiagQuery;

typedef struct CommunicationDiagReply {
    uint32_t nonce;
    uint32_t valid_frames;
    int32_t raw_speed;
    uint16_t pwm;
    uint16_t flags;
    uint32_t command_timestamp_ms;
    uint32_t capture_now_ms;
    uint32_t length_errors;
    uint32_t header_errors;
    uint32_t checksum_errors;
    uint32_t hardware_errors;
    /* startup_low + boundary_errors + spi_errors + sentinel_events +
     * diag_errors，模2^32。事件可重叠，非互斥坏帧数；diag_errors不计入A5。
     * spi_errors含可观察SR错误及TX供数不足；不保证检测所有物理TX欠载。 */
    uint32_t transport_errors;
    uint16_t tim2_psc;
    uint32_t tim2_arr;
    uint32_t tim2_ccr1;
    uint32_t fault_flags;
    uint8_t state_bits;
    uint8_t app_control_mode;
} CommunicationDiagReply;

static inline void communication_write_u32_le(uint8_t* destination, uint32_t value) {
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
    destination[2] = (uint8_t)(value >> 16U);
    destination[3] = (uint8_t)(value >> 24U);
}

static inline uint32_t communication_read_u32_le(const uint8_t* source) {
    return (uint32_t)source[0] | ((uint32_t)source[1] << 8U) |
           ((uint32_t)source[2] << 16U) | ((uint32_t)source[3] << 24U);
}

/* 仅供codec复用；先检查长度后才访问帧。 */
static inline CommunicationDiagResult communication_diag_validate_frame(
    const uint8_t* frame, size_t size, uint8_t head) {
    if (frame == NULL) return COMM_DIAG_RESULT_INVALID_ARGUMENT;
    if (size != COMM_DIAG_FRAME_SIZE) return COMM_DIAG_RESULT_INVALID_LENGTH;
    if (frame[COMM_DIAG_HEAD_OFFSET] != head) return COMM_DIAG_RESULT_INVALID_HEADER;
    if (frame[COMM_DIAG_VERSION_OFFSET] != COMM_DIAG_VERSION)
        return COMM_DIAG_RESULT_INVALID_VERSION;
    if (frame[COMM_DIAG_CHECKSUM_OFFSET] != communication_xor_checksum(
            frame + COMM_DIAG_PAYLOAD_OFFSET, COMM_DIAG_PAYLOAD_SIZE))
        return COMM_DIAG_RESULT_INVALID_CHECKSUM;
    return COMM_DIAG_RESULT_OK;
}

/* 同A5：输入输出不得重叠；失败不修改输出。nonce由上位机随机产生。 */
static inline CommunicationDiagResult communication_encode_diag_query(
    const CommunicationDiagQuery* query, uint8_t* frame, size_t size) {
    size_t index;
    if (query == NULL || frame == NULL) return COMM_DIAG_RESULT_INVALID_ARGUMENT;
    if (size != COMM_DIAG_FRAME_SIZE) return COMM_DIAG_RESULT_INVALID_LENGTH;
    for (index = 0; index < size; ++index) frame[index] = 0U;
    frame[COMM_DIAG_HEAD_OFFSET] = COMM_DIAG_QUERY_HEAD;
    frame[COMM_DIAG_VERSION_OFFSET] = COMM_DIAG_VERSION;
    communication_write_u32_le(frame + COMM_DIAG_NONCE_OFFSET, query->nonce);
    frame[COMM_DIAG_CHECKSUM_OFFSET] = communication_xor_checksum(
        frame + COMM_DIAG_PAYLOAD_OFFSET, COMM_DIAG_PAYLOAD_SIZE);
    return COMM_DIAG_RESULT_OK;
}

static inline CommunicationDiagResult communication_decode_diag_query(
    const uint8_t* frame, size_t size, CommunicationDiagQuery* query) {
    size_t index;
    CommunicationDiagResult result;
    if (query == NULL) return COMM_DIAG_RESULT_INVALID_ARGUMENT;
    result = communication_diag_validate_frame(frame, size, COMM_DIAG_QUERY_HEAD);
    if (result != COMM_DIAG_RESULT_OK) return result;
    for (index = COMM_DIAG_VALID_FRAMES_OFFSET; index < COMM_DIAG_CHECKSUM_OFFSET; ++index) {
        if (frame[index] != 0U) return COMM_DIAG_RESULT_INVALID_RESERVED;
    }
    query->nonce = communication_read_u32_le(frame + COMM_DIAG_NONCE_OFFSET);
    return COMM_DIAG_RESULT_OK;
}

static inline CommunicationDiagResult communication_encode_diag_reply(
    const CommunicationDiagReply* reply, uint8_t* frame, size_t size) {
    if (reply == NULL || frame == NULL) return COMM_DIAG_RESULT_INVALID_ARGUMENT;
    if (size != COMM_DIAG_FRAME_SIZE) return COMM_DIAG_RESULT_INVALID_LENGTH;
    frame[COMM_DIAG_HEAD_OFFSET] = COMM_DIAG_REPLY_HEAD;
    frame[COMM_DIAG_VERSION_OFFSET] = COMM_DIAG_VERSION;
    communication_write_u32_le(frame + COMM_DIAG_NONCE_OFFSET, reply->nonce);
    communication_write_u32_le(frame + COMM_DIAG_VALID_FRAMES_OFFSET, reply->valid_frames);
    communication_write_i32_le(frame + COMM_DIAG_RAW_SPEED_OFFSET, reply->raw_speed);
    communication_write_u16_le(frame + COMM_DIAG_PWM_OFFSET, reply->pwm);
    communication_write_u16_le(frame + COMM_DIAG_FLAGS_OFFSET, reply->flags);
    communication_write_u32_le(frame + COMM_DIAG_COMMAND_TIMESTAMP_OFFSET, reply->command_timestamp_ms);
    communication_write_u32_le(frame + COMM_DIAG_CAPTURE_NOW_OFFSET, reply->capture_now_ms);
    communication_write_u32_le(frame + COMM_DIAG_LENGTH_ERRORS_OFFSET, reply->length_errors);
    communication_write_u32_le(frame + COMM_DIAG_HEADER_ERRORS_OFFSET, reply->header_errors);
    communication_write_u32_le(frame + COMM_DIAG_CHECKSUM_ERRORS_OFFSET, reply->checksum_errors);
    communication_write_u32_le(frame + COMM_DIAG_HARDWARE_ERRORS_OFFSET, reply->hardware_errors);
    communication_write_u32_le(frame + COMM_DIAG_TRANSPORT_ERRORS_OFFSET, reply->transport_errors);
    communication_write_u16_le(frame + COMM_DIAG_TIM2_PSC_OFFSET, reply->tim2_psc);
    communication_write_u32_le(frame + COMM_DIAG_TIM2_ARR_OFFSET, reply->tim2_arr);
    communication_write_u32_le(frame + COMM_DIAG_TIM2_CCR1_OFFSET, reply->tim2_ccr1);
    communication_write_u32_le(frame + COMM_DIAG_FAULT_FLAGS_OFFSET, reply->fault_flags);
    frame[COMM_DIAG_STATE_OFFSET] = reply->state_bits;
    frame[COMM_DIAG_CONTROL_MODE_OFFSET] = reply->app_control_mode;
    frame[COMM_DIAG_RESERVED_OFFSET] = 0U;
    frame[COMM_DIAG_CHECKSUM_OFFSET] = communication_xor_checksum(
        frame + COMM_DIAG_PAYLOAD_OFFSET, COMM_DIAG_PAYLOAD_SIZE);
    return COMM_DIAG_RESULT_OK;
}

static inline CommunicationDiagResult communication_decode_diag_reply(
    const uint8_t* frame, size_t size, CommunicationDiagReply* reply) {
    CommunicationDiagReply decoded;
    CommunicationDiagResult result;
    if (reply == NULL) return COMM_DIAG_RESULT_INVALID_ARGUMENT;
    result = communication_diag_validate_frame(frame, size, COMM_DIAG_REPLY_HEAD);
    if (result != COMM_DIAG_RESULT_OK) return result;
    if (frame[COMM_DIAG_RESERVED_OFFSET] != 0U)
        return COMM_DIAG_RESULT_INVALID_RESERVED;
    decoded.nonce = communication_read_u32_le(frame + COMM_DIAG_NONCE_OFFSET);
    decoded.valid_frames = communication_read_u32_le(frame + COMM_DIAG_VALID_FRAMES_OFFSET);
    decoded.raw_speed = communication_read_i32_le(frame + COMM_DIAG_RAW_SPEED_OFFSET);
    decoded.pwm = communication_read_u16_le(frame + COMM_DIAG_PWM_OFFSET);
    decoded.flags = communication_read_u16_le(frame + COMM_DIAG_FLAGS_OFFSET);
    decoded.command_timestamp_ms = communication_read_u32_le(frame + COMM_DIAG_COMMAND_TIMESTAMP_OFFSET);
    decoded.capture_now_ms = communication_read_u32_le(frame + COMM_DIAG_CAPTURE_NOW_OFFSET);
    decoded.length_errors = communication_read_u32_le(frame + COMM_DIAG_LENGTH_ERRORS_OFFSET);
    decoded.header_errors = communication_read_u32_le(frame + COMM_DIAG_HEADER_ERRORS_OFFSET);
    decoded.checksum_errors = communication_read_u32_le(frame + COMM_DIAG_CHECKSUM_ERRORS_OFFSET);
    decoded.hardware_errors = communication_read_u32_le(frame + COMM_DIAG_HARDWARE_ERRORS_OFFSET);
    decoded.transport_errors = communication_read_u32_le(frame + COMM_DIAG_TRANSPORT_ERRORS_OFFSET);
    decoded.tim2_psc = communication_read_u16_le(frame + COMM_DIAG_TIM2_PSC_OFFSET);
    decoded.tim2_arr = communication_read_u32_le(frame + COMM_DIAG_TIM2_ARR_OFFSET);
    decoded.tim2_ccr1 = communication_read_u32_le(frame + COMM_DIAG_TIM2_CCR1_OFFSET);
    decoded.fault_flags = communication_read_u32_le(frame + COMM_DIAG_FAULT_FLAGS_OFFSET);
    decoded.state_bits = frame[COMM_DIAG_STATE_OFFSET];
    decoded.app_control_mode = frame[COMM_DIAG_CONTROL_MODE_OFFSET];
    *reply = decoded;
    return COMM_DIAG_RESULT_OK;
}

#endif  /* DYNAMICS_COMMUNICATION_CONFIG_H */
