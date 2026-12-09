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
    uint32_t feedback_can_id; /* Standard ID of the fast control feedback. */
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
    MOTOR_STOP_CONFIRM_TIMEOUT, MOTOR_STOP_BRAKE_TIMEOUT
} driver_motor_stop_reason_t;

typedef struct {
    uint32_t valid, timestamp_ms, state, state_age_ms, feedback_age_ms;
    driver_motor_stop_reason_t reason;
    uint32_t ack_age_ms;
    int32_t iq_cmd_ma;
    int32_t speed_cmd_rpm_x10;
    bool speed_mode;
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
    uint32_t rx_valid; /* Published fast feedback frames. */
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
    int32_t last_control_rpm_x10; /* Speed frame only; raw FOC axis. */
    bool speed_mode;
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
 * Node 0 uses 0x202/203/281..283; node 1 adds 0x10 to these IDs.
 * A zero rear config disables that node. */
bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT]);
bool driver_motor_prepare_for(driver_motor_id_t id);
bool driver_motor_prepared_for(driver_motor_id_t id);
bool driver_motor_stopped_for(driver_motor_id_t id);
bool driver_motor_busy_for(driver_motor_id_t id);
bool driver_motor_present_for(driver_motor_id_t id);
bool driver_motor_clear_fault_for(driver_motor_id_t id);
void driver_motor_get_diag_for(driver_motor_id_t id, driver_motor_diag_t *diag);
/* Explicit preparation may move the wheel (FOC's independent 8 A INIT).
 * It ends stopped and never queues a balance start. */
bool driver_motor_prepare(void);
bool driver_motor_prepared(void);
bool driver_motor_stopped(void);
bool driver_motor_busy(void);
/* RX publishes an atomic mailbox; driver_motor_tick consumes it and publishes
 * public feedback. Call state-changing APIs from TIM7 or with IRQs excluded. */
bool driver_motor_enable(driver_motor_id_t id, bool enable);
/* Operator stop of the flywheel: brake an existing healthy current session
 * to near zero, then disable. Never arms an unpowered or faulted motor.
 * Repeated requests preserve the braking deadline; enable(false)/ESTOP abort it. */
bool driver_motor_brake(void);
/* Host-only overspeed: brake the existing healthy current session and latch
 * the fault. Repeated requests preserve the deadline. Never re-arms,
 * clears a real FOC fault or resumes balancing. */
bool driver_motor_brake_after_overspeed(void);
/* Both motors accept shaft torque in a current session. Rejects an active
 * speed session; STOP before selecting the other mode. */
bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm);
/* Rear only: starts ARM_SPEED from prepared/stopped, or updates that session.
 * Sends motor-shaft rpm to the FOC's default local speed PI at 50 Hz.
 * Zero is active zero-speed control, not STOP. Rejects active torque mode. */
bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm);

/* Called from the fixed 2 ms scheduler. It never waits for a CAN frame. */
#ifdef REAR_UART
bool driver_motor_rear_phase(uint8_t data[28],uint32_t *age);
#endif
void driver_motor_tick(void);
typedef struct {
    uint32_t imu_sequence, publish_to_tick_cycles, tick_to_ready_cycles, ready_to_request_cycles;
    uint32_t request_cycle, replaced_torque;
    uint16_t session, sequence, request_to_sof_us, request_to_ack_us;
    int16_t iq_2ma;
} driver_motor_latency_t;
void driver_motor_latency_arm(void);
void driver_motor_latency_end(void);
unsigned driver_motor_latency_count(void);
bool driver_motor_latency_read(unsigned index, driver_motor_latency_t *row);
void driver_motor_latency_tick_begin(void);
void driver_motor_latency_ready(uint32_t imu_sequence, uint32_t publish_cycles);
/* Foreground diagnostic transaction, rear only. word: fffe=status, ffff=start,
 * 0..10=header, 11+=six words per point. No motor/lease changes. */
bool driver_motor_trace_request(uint16_t word, uint16_t generation);
unsigned driver_motor_trace_poll(uint32_t *value); /* 0 idle, 1 pending, 2 OK, 3 error */
void driver_motor_trace_cancel(void);

/* Called only by the global HAL FDCAN callbacks. */
void driver_motor_rx(uint32_t flags);
void driver_motor_error(void);
void driver_motor_can_error(uint32_t flags);
/* Healthy aligned FOC after a host-only stop: clear locally once stopped and
 * below the arm speed. Remote faults still use STOP/QUERY/CLEAR (may need INIT). */
bool driver_motor_clear_fault(void);

bool driver_motor_estop(void);

#endif
