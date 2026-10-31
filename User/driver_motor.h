#ifndef DRIVER_MOTOR_H
#define DRIVER_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DRIVER_MOTOR_REACTION_WHEEL = 0,
    DRIVER_MOTOR_REAR_WHEEL,
    DRIVER_MOTOR_COUNT
} driver_motor_id_t;

typedef struct {
    uint32_t command_can_id;
    uint32_t feedback_can_id; /* First of three classic extended feedback IDs. */
} driver_motor_config_t;

typedef struct {
    float speed_rpm; /* Body-axis sign; NAN when the FOC speed-valid bit is clear. */
    bool enabled; /* Matching ARM + accepted zero command + running feedback. */
    bool fault;
    uint32_t timestamp_ms;
    bool valid;
} driver_motor_feedback_t;

/* Reassembled protocol-v4 feedback, separate to keep existing aggregate initializers
 * of driver_motor_feedback_t source compatible. */
typedef struct {
    int32_t iq_ma;
    int16_t vq_mv; /* Limited q-axis voltage command, not measured winding voltage. */
    uint16_t applied_control_sequence;
    uint16_t status;
    int32_t rpm_x10;
    uint8_t setup_operation;
    uint8_t setup_result;
    uint16_t setup_sequence;
    uint8_t init_phase;
    uint16_t ilimit_ma;
    uint16_t vbus_mv; /* ADC bus voltage; Vq/Vbus are cached when status bit7 is clear. */
} driver_motor_protocol_feedback_t;

typedef enum {
    MOTOR_STOP_OTHER = 0, MOTOR_STOP_CAN_ERROR, MOTOR_STOP_SCHEDULER_GAP,
    MOTOR_STOP_TX_TIMEOUT, MOTOR_STOP_FEEDBACK_TIMEOUT, MOTOR_STOP_ACK_TIMEOUT,
    MOTOR_STOP_START_TIMEOUT, MOTOR_STOP_OVERSPEED, MOTOR_STOP_TX_REJECTED,
    MOTOR_STOP_CONFIRM_TIMEOUT
} driver_motor_stop_reason_t;

typedef struct {
    uint32_t valid, timestamp_ms, state, state_age_ms, feedback_age_ms;
    driver_motor_stop_reason_t reason;
    uint32_t ack_age_ms;
    int32_t iq_cmd_ma;
    uint16_t tx_sequence;
    uint16_t request_sequence;
    uint8_t request_operation, goal;
    driver_motor_protocol_feedback_t peer;
} driver_motor_stop_diag_t;

typedef struct {
    uint32_t tx_setup;
    uint32_t tx_control;
    uint32_t tx_stop;
    uint32_t tx_fail;
    uint32_t rx_valid; /* Complete validated snapshots, not individual fragments. */
    uint32_t rx_bad;   /* Frames rejected by ID/type/length checks. */
    uint32_t can_errors;
    uint32_t protocol_status; /* FDCAN PSR: BO/EP/LEC/DLEC. */
    uint32_t error_counters; /* FDCAN ECR: TEC/REC. */
    uint32_t tx_pending;
    uint32_t tx_occurred; /* Hardware buffer bits, not a frame counter. */
    uint32_t hal_error;
    uint32_t setup_state;
    uint32_t ack_age_ms; /* Filled by get_diag: valid advancing ACK age, UINT32_MAX if unavailable. */
    int32_t last_control_iq_ma; /* Last successfully submitted CAN target, raw FOC axis. */
    uint16_t last_control_sequence; /* Meaningful only when tx_control != 0. */
    uint16_t request_sequence;
    uint8_t request_operation;
    driver_motor_stop_diag_t first_stop; /* Frozen on first emergency/stop timeout. */
} driver_motor_diag_t;

extern volatile driver_motor_feedback_t
    driver_motor_feedback[DRIVER_MOTOR_COUNT];
extern volatile driver_motor_protocol_feedback_t
    driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
extern volatile driver_motor_diag_t driver_motor_diag;
void driver_motor_get_diag(driver_motor_diag_t *diag);

/* Owns FDCAN1 in normal app mode: classic CAN, 1 Mbps, extended data frames.
 * Only the reaction-wheel FOC is implemented; rear-wheel calls are stubs.
 * Current firmware uses fixed IDs; config does not provide node addressing. */
bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT]);
/* Explicit preparation may move the wheel (FOC's independent 8 A INIT).
 * It ends stopped and never queues a balance start. */
bool driver_motor_prepare(void);
bool driver_motor_prepared(void);
bool driver_motor_stopped(void);
bool driver_motor_busy(void);
/* RX publishes an atomic mailbox; driver_motor_tick consumes it and publishes
 * public feedback. Call state-changing APIs from TIM7 or with IRQs excluded. */
bool driver_motor_enable(driver_motor_id_t id, bool enable);
/* Reaction-wheel torque maps to Iq via the initial bench calibration in config.h.
 * Rear-wheel speed control is a stub; speeds use motor-shaft rpm. */
bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm);
bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm);

/* Called from the fixed 2 ms scheduler. It never waits for a CAN frame. */
void driver_motor_tick(void);

/* Called only by the global HAL FDCAN callbacks. */
void driver_motor_rx(uint32_t flags);
void driver_motor_error(void);
void driver_motor_can_error(uint32_t flags);
bool driver_motor_clear_fault(void);

bool driver_motor_estop(void);

#endif
