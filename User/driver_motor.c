#include "driver_motor.h"
#include "config.h"
#ifdef REAR_UART
#include "rear_serial.h"
#include "rear_wire.h"
#if APP_DEBUG_UART != 1
#error "USART3 belongs to the rear wheel; use USART1 for debug"
#endif
static uint32_t stop_token, keepalive_ms;
static uint8_t phase_partial[16];
static bool phase_waiting;
static volatile uint8_t phase_info[28];
static volatile uint32_t phase_ms;
static volatile bool phase_seen;
#endif
#include "app_debug.h"
#include "fdcan.h"
#include "foc_can_feedback.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define COMMAND_ID WHEEL_CURRENT
#define SETUP_ID WHEEL_SETUP
#define FEEDBACK_ID WHEEL_FAST
#define STOP_ID WHEEL_STOP
#define ESTOP_ID WHEEL_ESTOP_ALL
#define SESSION 0x01U
#define RUN 0x02U
#define ALIGNED 0x04U
#define FAULT_BITS 0xFF08U
#define REJECTED 0x10U
#define SEQUENCE 0x20U
#define SPEED 0x40U
#define POWERED 0x80U
#define QUERY 0U
#define INIT 1U
#define ARM 2U
#define CLEAR 3U
#define ARM_SPEED 4U
#define OK 3U
#define TX_TIMEOUT_MS 4U
#define SETUP_TIMEOUT_MS 1000U
#define INIT_TIMEOUT_MS 40000U
#define SETUP_HEARTBEAT_MS 100U

_Static_assert(MOTOR_IQ_SLEW_MA_S % 10U == 0 && MOTOR_BRAKE_IQ_SLEW_MA_S % 10U == 0 &&
               MOTOR_BRAKE_RELEASE_MA_S % 10U == 0,
               "CAN v5 slew resolution is 10 mA/s");
_Static_assert(MOTOR_RUN_ILIMIT_MA >= 50U && MOTOR_RUN_ILIMIT_MA <= 50000U,
               "Supported FOC run current limit is 50..50000 mA");
_Static_assert(MOTOR_RUN_ILIMIT_MA <= (uint32_t)INT16_MAX * 2U,
               "Wheel CAN current must fit int16 2 mA units");
_Static_assert(MOTOR_IQ_SLEW_MA_S == 0U ||
               (MOTOR_IQ_SLEW_MA_S >= 100U && MOTOR_IQ_SLEW_MA_S <= 250000U),
               "FOC protocol slew is 0 or 100..250000 mA/s");
_Static_assert(MOTOR_BRAKE_IQ_SLEW_MA_S >= 100U && MOTOR_BRAKE_IQ_SLEW_MA_S <= 250000U,
               "Braking requires a nonzero supported FOC current ramp");
_Static_assert(MOTOR_BRAKE_RELEASE_MA_S >= MOTOR_BRAKE_IQ_SLEW_MA_S &&
               MOTOR_BRAKE_RELEASE_MA_S <= 250000U,
               "Motoring-current release must be at least as fast as brake buildup");
_Static_assert(MOTOR_BRAKE_TRIP_RPM > WHEEL_TRIP_SPEED_RPM,
               "Brake shutdown speed must exceed the automatic braking trigger");

typedef enum { SETUP_QUERY, SETUP_IDLE, SETUP_SEND, SETUP_WAIT,
               SETUP_STREAM, SETUP_STOPPING, SETUP_FAULT } setup_state_t;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
typedef struct {
    driver_motor_id_t id;
    bool configured;
    uint32_t command_id, setup_id, feedback_id, stop_id, estop_id;
    uint32_t limit_ma;
    uint32_t control_ms, ack_timeout_ms, feedback_timeout_ms, start_timeout_ms;
    float ma_per_nm, sign, trip_rpm;
    volatile driver_motor_diag_t *diag;
setup_state_t setup_state;
bool fault_latched, enable_requested, ack_seen, running_seen;
bool setup_sent, stop_confirmed, stop_acked, arm_rx_glitch_seen;
bool control_sent, diagnostic_tx;
#if APP_CONTROL_PHASE_SYNC
bool torque_pending;
uint32_t replaced_torque;
#endif
volatile bool rx_error;
uint8_t operation, goal;
uint16_t setup_sequence, control_sequence, ack_sequence;
uint32_t state_started_ms, last_send_ms, progress_ms, last_tick_ms;
uint32_t tx_mask, tx_started_ms, stop_feedback_count;
float torque_request_nm;
float speed_request_rpm;
bool speed_mode;
bool braking, brake_settling;
bool overspeed_stop; /* Host-only speed trip: STOP preserves healthy FOC alignment. */
bool overspeed_braking;
uint32_t brake_started_ms, brake_settle_ms;
foc_feedback_cache_t cache;
/* RX only publishes a mailbox. TIM7 owns all transactions and public status.
 * Mask the short mailbox copy: TIM7 has higher priority than FDCAN RX. */
volatile driver_motor_protocol_feedback_t received;
volatile uint32_t received_ms, received_count;
uint32_t consumed_count;
driver_motor_protocol_feedback_t peer;
uint32_t peer_ms;
bool have_peer;

} motor_context_t;
static motor_context_t motors[DRIVER_MOTOR_COUNT];
static bool initialized;
static struct {
    volatile unsigned state;
    uint16_t token, word, generation;
    uint32_t began_ms, sent_ms;
    volatile uint32_t value;
    bool sent;
} trace;
#if APP_BALANCE_LATENCY
/* TIM7 owns the producer. Foreground reads individual records under PRIMASK.
 * The message marker is the slot number, unique within one finite capture. */
enum { LATENCY_ROWS = 96 };
static struct {
    driver_motor_latency_t rows[LATENCY_ROWS];
    uint32_t tick_cycles, ready_cycles, publish_cycles, imu_sequence;
    uint16_t request_stamp[LATENCY_ROWS];
    uint8_t ack_slot[256];
    volatile unsigned count;
    bool armed, ready, observe_ack;
} latency;

static void latency_tx_events(void)
{
    while (hfdcan1.Instance->TXEFS & FDCAN_TXEFS_EFFL) {
        FDCAN_TxEventFifoTypeDef e;
        if (HAL_FDCAN_GetTxEvent(&hfdcan1, &e) != HAL_OK) break;
        unsigned i = e.MessageMarker;
        if (i < latency.count && e.Identifier == COMMAND_ID && e.EventType == FDCAN_TX_EVENT)
            latency.rows[i].request_to_sof_us = (uint16_t)(e.TxTimestamp - latency.request_stamp[i]);
    }
}

void driver_motor_latency_arm(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    /* Old events are also drained immediately before each measured submission. */
    if (initialized) latency_tx_events();
    latency.count = 0;
    latency.ready = false;
    latency.armed = true;
    latency.observe_ack = true;
    __set_PRIMASK(mask);
}

void driver_motor_latency_tick_begin(void)
{
    if (latency.armed) latency.tick_cycles = DWT->CYCCNT;
}

void driver_motor_latency_ready(uint32_t imu_sequence, uint32_t publish_cycles)
{
    if (!latency.armed) return;
    latency.ready_cycles = DWT->CYCCNT;
    latency.imu_sequence = imu_sequence;
    latency.publish_cycles = publish_cycles;
    latency.ready = true;
}

void driver_motor_latency_end(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    latency.armed = latency.ready = latency.observe_ack = false;
    if (initialized) latency_tx_events();
    __set_PRIMASK(mask);
}

unsigned driver_motor_latency_count(void) { return latency.count; }

bool driver_motor_latency_read(unsigned i, driver_motor_latency_t *row)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool ok = i < latency.count;
    if (ok) *row = latency.rows[i];
    __set_PRIMASK(mask);
    return ok;
}

#endif

static void trace_tick(uint32_t now);
static volatile driver_motor_diag_t rear_diag;
static void reap_tx(motor_context_t *m, uint32_t now);

static motor_context_t *motor(driver_motor_id_t id) {
    return (unsigned)id < DRIVER_MOTOR_COUNT && initialized && motors[id].configured ? &motors[id] : NULL;
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static bool fresh(motor_context_t *m, uint32_t now) { return m->have_peer && (uint32_t)(now-m->peer_ms) <= m->feedback_timeout_ms; }
static bool off(motor_context_t *m) {
    return !(m->peer.status & (SESSION | RUN | POWERED)) && m->peer.init_phase == 0U &&
           m->peer.setup_result != 1U && m->peer.setup_result != 2U;
}
static bool near_stopped(motor_context_t *m) {
    return (m->peer.status & SPEED) &&
           fabsf((float)m->peer.rpm_x10 * 0.1f) < WHEEL_ARM_SPEED_RPM;
}
static bool arm_speed_allowed(motor_context_t *m, uint32_t now) {
    return fresh(m, now) && near_stopped(m);
}
static void transition(motor_context_t *m, setup_state_t state, uint32_t now) {
#if APP_CONTROL_PHASE_SYNC
    m->torque_pending = false;
#endif
    m->setup_state = state; m->state_started_ms = now; m->setup_sent = false;
    m->diag->setup_state = (uint32_t)state;
}
static void capture_first_stop(motor_context_t *m, uint32_t now, driver_motor_stop_reason_t reason) {
    if (m->diag->first_stop.valid) return;
    m->diag->first_stop = (driver_motor_stop_diag_t){
        .valid = 1U, .timestamp_ms = now, .state = (uint32_t)m->setup_state,
        .state_age_ms = now - m->state_started_ms,
        .feedback_age_ms = m->have_peer ? now - m->peer_ms : UINT32_MAX,
        .reason = reason, .ack_age_ms = now - m->progress_ms,
        .iq_cmd_ma = m->diag->last_control_iq_ma,
        .speed_cmd_rpm_x10 = m->diag->last_control_rpm_x10,
        .speed_mode = m->speed_mode,
        .tx_sequence = m->diag->last_control_sequence,
        .request_sequence = m->diag->request_sequence,
        .request_operation = m->diag->request_operation,
        .goal = m->goal, .peer = m->peer
    };
    if (m->id == DRIVER_MOTOR_REACTION_WHEEL) app_debug_motor_stop();
}
static void begin_stop(motor_context_t *m, bool emergency, uint32_t now) {
#ifdef REAR_UART
    /* Escalating an in-flight STOP needs a distinct acknowledgement for ESTOP. */
    bool escalate = m->id == DRIVER_MOTOR_REAR_WHEEL && emergency && !m->fault_latched;
#endif
    if (emergency) capture_first_stop(m, now, MOTOR_STOP_OTHER);
    if (emergency) { m->fault_latched = true; m->overspeed_stop = false; }
    m->braking = m->brake_settling = false;
    m->overspeed_braking = false;
    m->enable_requested = false; m->torque_request_nm = 0.0f; m->ack_seen = m->running_seen = false;
    m->speed_request_rpm = 0.0f;
    driver_motor_feedback[m->id].enabled = false;
    if (m->setup_state == SETUP_STOPPING) {
#ifdef REAR_UART
        if (!escalate) return;
#else
        return;
#endif
    }
    m->stop_confirmed = m->stop_acked = false;
#ifdef REAR_UART
    if (m->id == DRIVER_MOTOR_REAR_WHEEL) ++stop_token;
#endif
    transition(m, SETUP_STOPPING, now);
    /* Abort any queued old target before submitting the urgent stop. */
    if (m->tx_mask) (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, m->tx_mask);
}
static void fault_stop(motor_context_t *m, driver_motor_stop_reason_t reason, uint32_t now) {
    capture_first_stop(m, now, reason);
    if (m->id == DRIVER_MOTOR_REACTION_WHEEL && reason == MOTOR_STOP_OVERSPEED) {
        /* Keep the live current loop through a host-only speed trip.
         * STOP followed by ARM at high speed can cause a zero-Iq inrush. */
        if (driver_motor_brake_after_overspeed()) return;
        /* If active braking is unavailable, disable and retain alignment. */
        m->fault_latched = true; m->overspeed_stop = true;
        m->goal = QUERY; begin_stop(m, false, now); return;
    }
    begin_stop(m, true, now);
}
static bool transmit(motor_context_t *m, uint32_t id, const uint8_t *data, uint32_t length, uint32_t now) {
#ifdef REAR_UART
    if (m->id == DRIVER_MOTOR_REAR_WHEEL) {
        uint8_t token[4];
        bool stop = id == m->stop_id || id == m->estop_id;
        if (stop) {
            for (unsigned i=0;i<4;++i) token[i]=(uint8_t)(stop_token>>(8*i));
        } else if (RearSerialBusy()) return false;
        if (!RearSerialSend(id,stop ? token : data,stop ? 4 : 8)) return false;
    } else
#endif
    {
        /* Reap completed slots before HAL may reuse them for another node. Each
         * node owns at most one pending frame; neither waits for the other node. */
        for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i)
            if (motors[i].configured) reap_tx(&motors[i], now);
        if (m->tx_mask || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) return false;
        /* Hardware can complete a frame between the sweep and this call. Reap
         * the exact slot HAL will reuse before TXBAR clears its old TXBTO bit. */
        uint32_t slot = 1U << ((hfdcan1.Instance->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos);
        for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
            if (!(motors[i].tx_mask & slot)) continue;
            reap_tx(&motors[i], now);
            if (motors[i].tx_mask & slot) return false;
        }
        FDCAN_TxHeaderTypeDef h = {0};
        h.Identifier = id; h.IdType = FDCAN_STANDARD_ID; h.TxFrameType = FDCAN_DATA_FRAME;
        h.DataLength = length; h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        h.BitRateSwitch = FDCAN_BRS_OFF; h.FDFormat = FDCAN_CLASSIC_CAN;
        h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
#if APP_BALANCE_LATENCY
        bool measure = latency.ready && m->id == DRIVER_MOTOR_REACTION_WHEEL &&
                       id == m->command_id && m->running_seen && !m->braking;
        uint32_t request_cycles = 0;
        uint16_t stamp = 0;
        if (measure) {
            latency_tx_events();
            h.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
            h.MessageMarker = latency.count;
            stamp = (uint16_t)hfdcan1.Instance->TSCV;
            request_cycles = DWT->CYCCNT;
        }
#endif
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data) != HAL_OK) {
            ++m->diag->tx_fail; return false;
        }
#if APP_BALANCE_LATENCY
        if (measure) {
            unsigned i = latency.count;
            latency.request_stamp[i] = stamp;
            latency.ack_slot[(uint8_t)m->control_sequence] = i;
            latency.rows[i] = (driver_motor_latency_t){
                .session = m->setup_sequence, .sequence = m->control_sequence,
                .request_cycle = request_cycles,
#if APP_CONTROL_PHASE_SYNC
                .replaced_torque = m->replaced_torque,
#endif
                .iq_2ma = wheel_i16(data), .imu_sequence = latency.imu_sequence,
                .publish_to_tick_cycles = latency.tick_cycles - latency.publish_cycles,
                .tick_to_ready_cycles = latency.ready_cycles - latency.tick_cycles,
                .ready_to_request_cycles = request_cycles - latency.ready_cycles,
                .request_to_sof_us = UINT16_MAX, .request_to_ack_us = UINT16_MAX
            };
            latency.count++;
            if (latency.count == LATENCY_ROWS) latency.armed = false;
        }
#endif
        m->tx_mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    }
    m->tx_started_ms = now;
    m->diagnostic_tx = id == m->setup_id && length == FDCAN_DLC_BYTES_8 && data[0] == 0x70U;
    if (m->diagnostic_tx) return true; /* Preserve control cadence and ACK bookkeeping. */
    m->last_send_ms = now;
    if (id == m->setup_id) ++m->diag->tx_setup;
    else if (id == m->command_id || id == m->command_id + 1U) ++m->diag->tx_control;
    else ++m->diag->tx_stop;
    return true;
}
static bool send_setup(motor_context_t *m, uint8_t op, uint32_t now) {
    uint32_t limit = (op == INIT || op == ARM || op == ARM_SPEED) ? m->limit_ma : 0U;
    uint8_t data[8] = {op, WHEEL_CAN_VERSION, (uint8_t)m->setup_sequence, (uint8_t)(m->setup_sequence >> 8),
        (uint8_t)limit, (uint8_t)(limit >> 8), (uint8_t)(limit >> 16), (uint8_t)(limit >> 24)};
    if (!transmit(m, m->setup_id, data, FDCAN_DLC_BYTES_8, now)) return false;
    m->diag->request_sequence = m->setup_sequence;
    m->diag->request_operation = op;
    return true;
}
static bool send_control(motor_context_t *m, uint32_t now) {
    if (m->speed_mode) {
        /* The FOC initializes its speed reference from measured RPM at ARM.
         * Unlike a zero-Iq startup, zero RPM would actively brake the shaft. */
        int32_t rpm_x10 = (int32_t)(m->speed_request_rpm * m->sign * 10.0f);
        uint8_t data[8];
        wheel_command(data, (int16_t)rpm_x10, 0U, m->setup_sequence, m->control_sequence);
        if (!transmit(m, m->command_id + 1U, data, FDCAN_DLC_BYTES_8, now)) return false;
        m->diag->last_control_iq_ma = 0;
        m->diag->last_control_rpm_x10 = rpm_x10;
        m->diag->last_control_sequence = m->control_sequence++;
        m->control_sent = true;
        return true;
    }
    /* No balance torque until a zero-Iq command has actually been accepted. */
    float current = m->running_seen ? m->torque_request_nm * m->ma_per_nm * m->sign : 0.0f;
    uint32_t slew = m->braking ? MOTOR_BRAKE_IQ_SLEW_MA_S : MOTOR_IQ_SLEW_MA_S;
    if (m->braking && m->running_seen) {
        /* Both values use raw FOC axis: braking must oppose measured motion
         * regardless of the vehicle's MOTOR_REACTION_SIGN installation. */
        float rpm = (float)m->peer.rpm_x10 * 0.1f;
        float limit = fminf((float)MOTOR_BRAKE_ILIMIT_MA, (float)m->limit_ma);
        current = -fmaxf(-1.0f, fminf(1.0f, rpm / MOTOR_BRAKE_TAPER_RPM)) * limit;
        /* Do not spend the slow braking ramp still accelerating the wheel.
         * Keep the opposing target bounded; switch back to the buildup rate
         * as soon as fresh measured Iq stops driving in the rotation direction.
         * Feedback delay can carry the faster ramp slightly through zero. */
        if ((m->peer.rpm_x10 > 0 && m->peer.iq_ma > 0) ||
            (m->peer.rpm_x10 < 0 && m->peer.iq_ma < 0))
            slew = MOTOR_BRAKE_RELEASE_MA_S;
    }
    current = fmaxf(-(float)m->limit_ma, fminf((float)m->limit_ma, current));
    int16_t iq = (int16_t)(current * 0.5f); /* 2 mA/unit, toward zero. */
    uint8_t data[8];
    wheel_command(data, iq, (uint16_t)(slew / 10U), m->setup_sequence, m->control_sequence);
    if (!transmit(m, m->command_id, data, FDCAN_DLC_BYTES_8, now)) return false;
#if APP_CONTROL_PHASE_SYNC
    m->torque_pending = false;
#endif
    m->diag->last_control_iq_ma = (int32_t)iq * 2;
    m->diag->last_control_sequence = m->control_sequence;
    ++m->control_sequence;
    m->control_sent = true;
    return true;
}
static void handle_feedback(motor_context_t *m, uint32_t now) {
    if (m->setup_state == SETUP_WAIT && m->operation != CLEAR && (m->peer.status & FAULT_BITS)) {
        begin_stop(m, true, now); return;
    }
    if (m->setup_state == SETUP_IDLE && !off(m)) {
        /* A reset/reconnected m->peer or another controller cannot start output
         * behind the application's STOP state. */
        m->goal = QUERY; begin_stop(m, true, now); return;
    }
    if (m->setup_state == SETUP_QUERY && m->setup_sent) {
        m->setup_sequence = (uint16_t)(m->peer.setup_sequence + 1U);
        if (!off(m)) { m->goal = QUERY; begin_stop(m, false, now); return; }
        if (m->goal == QUERY) { m->stop_confirmed = true; transition(m, SETUP_IDLE, now); return; }
        if (m->goal != CLEAR && (m->peer.status & FAULT_BITS)) { begin_stop(m, true, now); return; }
        if ((m->goal == ARM || m->goal == ARM_SPEED) && (!(m->peer.status & ALIGNED) || !arm_speed_allowed(m, now))) {
            begin_stop(m, true, now); return;
        }
        m->operation = m->goal; transition(m, SETUP_SEND, now);
    } else if (m->setup_state == SETUP_WAIT && m->peer.setup_operation == m->operation &&
               m->peer.setup_sequence == m->setup_sequence) {
        if (m->peer.setup_result >= 4U) { begin_stop(m, true, now); return; }
        if (m->peer.setup_result != OK) return;
        bool valid = !(m->peer.status & (FAULT_BITS | RUN | POWERED)) && m->peer.init_phase == 0U;
        if (m->operation == CLEAR) valid = valid && !(m->peer.status & SESSION);
        else valid = valid && (m->peer.status & ALIGNED) && m->peer.ilimit_ma == m->limit_ma &&
                             ((m->operation == ARM || m->operation == ARM_SPEED) ==
                              ((m->peer.status & SESSION) != 0U));
        if (!valid) { begin_stop(m, true, now); return; }
        if (m->operation == ARM || m->operation == ARM_SPEED) {
            if (!arm_speed_allowed(m, now)) { begin_stop(m, true, now); return; }
            m->control_sequence = (uint16_t)(m->peer.applied_control_sequence + 1U);
            m->ack_sequence = m->peer.applied_control_sequence;
            m->ack_seen = m->running_seen = false; m->progress_ms = now;
            m->control_sent = false;
            transition(m, SETUP_STREAM, now);
        } else {
            m->stop_confirmed = true;
            transition(m, SETUP_IDLE, now); /* INIT never automatically proceeds to ARM. */
        }
    } else if (m->setup_state == SETUP_STREAM) {
        if (m->speed_mode && (m->peer.setup_operation != ARM_SPEED ||
            m->peer.setup_sequence != m->setup_sequence || m->peer.setup_result != OK)) {
            begin_stop(m, true, now); return;
        }
        uint16_t advance = (uint16_t)(m->peer.applied_control_sequence - m->ack_sequence);
        uint16_t submitted = (uint16_t)(m->control_sequence - 1U - m->ack_sequence);
        if ((m->peer.status & SEQUENCE) && advance != 0U && advance < 0x8000U && advance <= submitted) {
            m->ack_sequence = m->peer.applied_control_sequence; m->ack_seen = true; m->progress_ms = now;
        }
        uint16_t required = SESSION | ALIGNED | SPEED;
        /* A first accepted command precedes v22d's 20 ms power-stage delay.
         * Torque sessions hold zero Iq; speed sessions ramp locally in FOC. */
        if (m->ack_seen && (m->peer.status & (RUN | POWERED | SEQUENCE)) == (RUN | POWERED | SEQUENCE))
            m->running_seen = true;
        if (m->running_seen) required |= RUN | POWERED | SEQUENCE;
        if ((m->peer.status & (FAULT_BITS | REJECTED)) || (m->peer.status & required) != required ||
            m->peer.ilimit_ma != m->limit_ma || m->peer.init_phase) begin_stop(m, true, now);
    }
}

bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT]) {
    if (!config || !isfinite(MOTOR_IQ_MA_PER_NM) || MOTOR_IQ_MA_PER_NM <= 0.0f ||
        !isfinite(MOTOR_REAR_IQ_MA_PER_NM) || MOTOR_REAR_IQ_MA_PER_NM <= 0.0f) return false;
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        uint32_t offset = 0x10U * i;
        if ((config[i].command_can_id && config[i].command_can_id != COMMAND_ID + offset) ||
            (config[i].feedback_can_id && config[i].feedback_can_id != FEEDBACK_ID + offset)) return false;
        if (i && (!config[i].command_can_id != !config[i].feedback_can_id)) return false;
    }
    initialized = false;
    memset(&trace, 0, sizeof(trace));
    memset(motors, 0, sizeof(motors));
    memset((void *)driver_motor_feedback, 0, sizeof(driver_motor_feedback));
    memset((void *)driver_motor_protocol_feedback, 0, sizeof(driver_motor_protocol_feedback));
    memset((void *)&driver_motor_diag, 0, sizeof(driver_motor_diag));
    memset((void *)&rear_diag, 0, sizeof(rear_diag));
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        motor_context_t *m = &motors[i];
        uint32_t offset = 0x10U * i;
        m->id = (driver_motor_id_t)i;
        m->configured = i == 0 || config[i].command_can_id != 0;
        m->command_id = COMMAND_ID + offset; m->setup_id = SETUP_ID + offset;
        m->feedback_id = FEEDBACK_ID + offset; m->stop_id = STOP_ID + offset;
        m->estop_id = 0x082U + offset; /* Node-local ESTOP; 0x080 remains broadcast. */
        m->diag = i == 0 ? &driver_motor_diag : &rear_diag;
        m->limit_ma = i == 0 ? MOTOR_RUN_ILIMIT_MA : MOTOR_REAR_ILIMIT_MA;
        m->control_ms = i == 0 ? CONTROL_PERIOD_MS : MOTOR_REAR_CONTROL_MS;
        m->ack_timeout_ms = i == 0 ? MOTOR_ACK_TIMEOUT_MS : MOTOR_REAR_ACK_TIMEOUT_MS;
        m->feedback_timeout_ms = i == 0 ? MOTOR_TIMEOUT_MS : MOTOR_REAR_FEEDBACK_TIMEOUT_MS;
        m->start_timeout_ms = i == 0 ? MOTOR_START_TIMEOUT_MS : MOTOR_REAR_START_TIMEOUT_MS;
        m->ma_per_nm = i == 0 ? MOTOR_IQ_MA_PER_NM : MOTOR_REAR_IQ_MA_PER_NM;
        m->sign = i == 0 ? MOTOR_REACTION_SIGN : MOTOR_REAR_SIGN;
        m->trip_rpm = i == 0 ? WHEEL_TRIP_SPEED_RPM : MOTOR_REAR_TRIP_RPM;
        m->goal = QUERY; m->operation = QUERY; m->last_tick_ms = HAL_GetTick();
        transition(m, SETUP_QUERY, m->last_tick_ms);
        if (!m->configured) continue;
#ifdef REAR_UART
        if (i == DRIVER_MOTOR_REAR_WHEEL) {
            phase_seen = phase_waiting = false;
            keepalive_ms = HAL_GetTick();
            if (!RearSerialStart()) return false;
            continue;
        }
#endif
        FDCAN_FilterTypeDef filter = {0};
        filter.IdType = FDCAN_STANDARD_ID; filter.FilterType = FDCAN_FILTER_RANGE;
        filter.FilterIndex = i; filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1 = m->feedback_id; filter.FilterID2 = m->feedback_id + (i == DRIVER_MOTOR_REAR_WHEEL ? 3U : 2U);
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan1,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
            FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR |
            FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RAM_ACCESS_FAILURE, 0U) != HAL_OK ||
#if APP_BALANCE_LATENCY
        HAL_FDCAN_ConfigTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_PRESC_1) != HAL_OK ||
        HAL_FDCAN_EnableTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_INTERNAL) != HAL_OK ||
#endif
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return false;
    initialized = true;
    return true;
}
bool driver_motor_stopped_for(driver_motor_id_t id) {
    motor_context_t *m = motor(id);
    if (!m) return false;
    return initialized && m->stop_confirmed && fresh(m, HAL_GetTick()) && off(m) &&
           (m->setup_state == SETUP_IDLE || m->setup_state == SETUP_FAULT);
}
bool driver_motor_prepared_for(driver_motor_id_t id) {
    motor_context_t *m = motor(id);
    if (!m) return false;
    return driver_motor_stopped_for(m->id) && !m->fault_latched && !(m->peer.status & FAULT_BITS) &&
           (m->peer.status & ALIGNED);
}
bool driver_motor_busy_for(driver_motor_id_t id) {
    motor_context_t *m = motor(id);
    if (!m) return false;
    return initialized && m->setup_state != SETUP_IDLE && m->setup_state != SETUP_FAULT;
}
bool driver_motor_present_for(driver_motor_id_t id) { return motor(id) != NULL; }
bool driver_motor_prepare_for(driver_motor_id_t id) {
    motor_context_t *m = motor(id);
    if (!m) return false;
    if (!driver_motor_stopped_for(m->id) || m->fault_latched || (m->peer.status & FAULT_BITS)) return false;
    m->goal = INIT; transition(m, SETUP_QUERY, HAL_GetTick()); return true;
}
bool driver_motor_enable(driver_motor_id_t id, bool enable) {
    motor_context_t *m = motor(id);
    if (!m) return !enable && id == DRIVER_MOTOR_REAR_WHEEL;
    if (!enable) {
        m->goal = QUERY;
        if (!driver_motor_stopped_for(m->id)) begin_stop(m, false, HAL_GetTick());
        return true;
    }
    if (m->braking) return false;
    if (m->enable_requested) return !m->fault_latched && !m->speed_mode;
    if (!driver_motor_prepared_for(m->id) || !near_stopped(m)) return false;
    m->enable_requested = true; m->stop_confirmed = false;
    m->torque_request_nm = 0.0f; m->goal = ARM;
    m->speed_mode = m->diag->speed_mode = false;
#ifdef REAR_UART
    if (id == DRIVER_MOTOR_REAR_WHEEL) m->ack_timeout_ms = MOTOR_REAR_ACK_TIMEOUT_MS;
#endif
    m->speed_request_rpm = 0.0f; m->diag->last_control_rpm_x10 = 0;
    transition(m, SETUP_QUERY, HAL_GetTick()); return true;
}
bool driver_motor_brake(void) {
    motor_context_t *m = motor(DRIVER_MOTOR_REACTION_WHEEL);
    if (!m) return false;
    uint32_t now = HAL_GetTick();
    if (m->braking) return true;
    if (m->setup_state != SETUP_STREAM || !m->running_seen || m->speed_mode ||
        m->fault_latched || m->rx_error || !fresh(m, now) ||
        (m->peer.status & (FAULT_BITS | REJECTED)) || !(m->peer.status & SPEED) ||
        fabsf((float)m->peer.rpm_x10 * 0.1f) <= MOTOR_BRAKE_ZERO_RPM)
        return driver_motor_enable(DRIVER_MOTOR_REACTION_WHEEL, false);
    m->braking = true; m->brake_settling = false; m->brake_started_ms = now;
    m->torque_request_nm = 0.0f;
    return true;
}
bool driver_motor_brake_after_overspeed(void) {
    motor_context_t *m = motor(DRIVER_MOTOR_REACTION_WHEEL);
    uint32_t now = HAL_GetTick();
    if (!m || m->setup_state != SETUP_STREAM || !m->running_seen || m->speed_mode)
        return false; /* Never re-arm a coasting flywheel. */
    const uint16_t required = SESSION | RUN | POWERED | ALIGNED | SPEED | SEQUENCE;
    if ((m->fault_latched && !m->overspeed_stop) || m->rx_error || hfdcan1.ErrorCode ||
        (hfdcan1.Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) || !fresh(m, now) ||
        (m->peer.status & (FAULT_BITS | REJECTED)) || (m->peer.status & required) != required ||
        fabsf((float)m->peer.rpm_x10 * 0.1f) >= MOTOR_BRAKE_TRIP_RPM) return false;
    if (m->overspeed_braking) return true; /* Preserve the original deadline. */
    if (fabsf((float)m->peer.rpm_x10 * 0.1f) <= MOTOR_BRAKE_ZERO_RPM) return false;
    capture_first_stop(m, now, MOTOR_STOP_OVERSPEED);
    m->fault_latched = m->overspeed_stop = true;
    m->overspeed_braking = true;
    if (!m->braking) {
        m->braking = true; m->brake_settling = false; m->brake_started_ms = now;
    }
    m->torque_request_nm = 0.0f;
    return true;
}
bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm) {
    motor_context_t *m = motor(id);
    if (!m || !isfinite(torque_nm) || (m->enable_requested && m->speed_mode)) return false;
#if APP_CONTROL_PHASE_SYNC
    if (id == DRIVER_MOTOR_REACTION_WHEEL && m->setup_state == SETUP_STREAM && m->running_seen && !m->braking) {
        if (m->torque_pending) ++m->replaced_torque;
        m->torque_pending = true;
    }
#endif
    m->torque_request_nm = fmaxf(-(m->limit_ma / m->ma_per_nm), fminf((m->limit_ma / m->ma_per_nm), torque_nm));
    return true;
}
bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm) {
    motor_context_t *m = motor(id);
    if (!m || id != DRIVER_MOTOR_REAR_WHEEL || !isfinite(speed_rpm) ||
        fabsf(speed_rpm) >= MOTOR_REAR_SPEED_LIMIT_RPM || m->fault_latched) return false;
    if (m->enable_requested) {
        if (!m->speed_mode) return false;
    } else {
        if (!driver_motor_prepared_for(id) || !near_stopped(m)) return false;
        m->enable_requested = true; m->stop_confirmed = false;
        m->speed_mode = m->diag->speed_mode = true;
#ifdef REAR_UART
        m->ack_timeout_ms = MOTOR_REAR_UART_SPEED_ACK_TIMEOUT_MS;
#endif
        m->torque_request_nm = 0.0f; m->diag->last_control_iq_ma = 0;
        m->diag->last_control_rpm_x10 = 0;
        m->goal = ARM_SPEED; transition(m, SETUP_QUERY, HAL_GetTick());
    }
    m->speed_request_rpm = speed_rpm;
    return true;
}

static void tick_motor(motor_context_t *m);

static void reap_tx(motor_context_t *m, uint32_t now) {
    /* One outstanding hardware request per node; no old-target backlog. */
    if (m->tx_mask) {
        if (!HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, m->tx_mask)) {
            bool ack = (hfdcan1.Instance->TXBTO & m->tx_mask) != 0U;
            m->tx_mask = 0U;
            if (m->diagnostic_tx) { m->diagnostic_tx = false; return; }
            if (m->setup_state == SETUP_STOPPING && m->setup_sent && ack && !m->stop_acked) {
                m->stop_acked = true; m->stop_feedback_count = m->received_count;
            } else if (!ack && m->setup_state != SETUP_STOPPING && m->setup_state != SETUP_FAULT) {
                ++m->diag->tx_fail; m->goal = QUERY; fault_stop(m, MOTOR_STOP_TX_REJECTED, now);
            }
        } else if ((uint32_t)(now-m->tx_started_ms) >= TX_TIMEOUT_MS) {
            ++m->diag->tx_fail;
            (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, m->tx_mask);
            if (m->diagnostic_tx) {
                /* Keep ownership until abort completes; diagnostics cannot
                 * latch a motor fault or acknowledge an unrelated STOP. */
                return;
            }
            m->goal = QUERY; fault_stop(m, MOTOR_STOP_TX_TIMEOUT, now);
        }
    }
}

void driver_motor_tick(void) {
    if (!initialized) return;
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i)
        if (motors[i].configured) reap_tx(&motors[i], now);
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i)
        if (motors[i].configured) tick_motor(&motors[i]);
#if APP_BALANCE_LATENCY
    latency.ready = false;
    if (hfdcan1.Instance->TXEFS & FDCAN_TXEFS_EFFL) latency_tx_events();
#endif
#ifdef REAR_UART
    motor_context_t *rear=&motors[DRIVER_MOTOR_REAR_WHEEL];
    if (rear->configured && fresh(rear,now) && (uint32_t)(now-keepalive_ms)>=20U &&
        !RearSerialBusy() && RearSerialSend(REAR_KEEPALIVE,NULL,0)) keepalive_ms=now;
#endif
    trace_tick(now); /* Control and STOP have priority over diagnostics. */
}

bool driver_motor_trace_request(uint16_t word, uint16_t generation) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    bool ok=motor(DRIVER_MOTOR_REAR_WHEEL) && trace.state!=1U;
    if (ok) {
        ++trace.token; trace.word=word; trace.generation=generation;
        trace.began_ms=HAL_GetTick(); trace.sent=false; trace.value=0U; trace.state=1U;
    }
    __set_PRIMASK(mask); return ok;
}
unsigned driver_motor_trace_poll(uint32_t *value) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    unsigned state=trace.state; if (value) *value=trace.value;
    __set_PRIMASK(mask); return state;
}
void driver_motor_trace_cancel(void) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    trace.state=0U;
    __set_PRIMASK(mask);
}
static void trace_tick(uint32_t now) {
    if (trace.state!=1U) return;
    motor_context_t *m=motor(DRIVER_MOTOR_REAR_WHEEL);
    if (!m || (uint32_t)(now-trace.began_ms)>=250U) {
        trace.value=8U; trace.state=3U; return;
    }
    if (trace.word<0xfffcU && !driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL)) {
        trace.value=3U; trace.state=3U; return;
    }
    if (m->setup_state!=SETUP_IDLE && m->setup_state!=SETUP_FAULT && m->setup_state!=SETUP_STREAM) return;
    if (m->rx_error || !fresh(m,now) || m->tx_mask ||
        (trace.sent && (uint32_t)(now-trace.sent_ms)<30U)) return;
    uint8_t data[8]={0x70U,1U,(uint8_t)trace.token,(uint8_t)(trace.token>>8),
        (uint8_t)trace.word,(uint8_t)(trace.word>>8),(uint8_t)trace.generation,(uint8_t)(trace.generation>>8)};
    if (transmit(m,m->setup_id,data,FDCAN_DLC_BYTES_8,now)) {
        trace.sent=true; trace.sent_ms=now;
    }
}

static void tick_motor(motor_context_t *m) {
    uint32_t now = HAL_GetTick();
    bool new_feedback = m->received_count != m->consumed_count;
    if (new_feedback) {
        m->peer = m->received; m->peer_ms = m->received_ms; m->consumed_count = m->received_count; m->have_peer = true;
        driver_motor_protocol_feedback[m->id] = m->peer;
    }
    if (m->rx_error || (m->setup_state == SETUP_STREAM && (uint32_t)(now-m->last_tick_ms) > 10U)) {
        driver_motor_stop_reason_t reason = m->rx_error ? MOTOR_STOP_CAN_ERROR : MOTOR_STOP_SCHEDULER_GAP;
        m->rx_error = false; m->goal = QUERY; fault_stop(m, reason, now);
    }
    m->last_tick_ms = now;
    if (m->overspeed_stop && new_feedback && (m->peer.status & FAULT_BITS))
        m->overspeed_stop = false; /* A real FOC fault requires normal recovery. */
    if (new_feedback && m->setup_state != SETUP_STOPPING && m->setup_state != SETUP_FAULT)
        handle_feedback(m, now);
    if (m->setup_state == SETUP_QUERY) {
        if ((uint32_t)(now-m->state_started_ms) >= SETUP_TIMEOUT_MS) begin_stop(m, true, now);
        else if (!m->setup_sent || (uint32_t)(now-m->last_send_ms) >= 100U)
            m->setup_sent = send_setup(m, QUERY, now) || m->setup_sent;
    } else if (m->setup_state == SETUP_SEND) {
        if ((uint32_t)(now-m->state_started_ms) >= SETUP_TIMEOUT_MS) begin_stop(m, true, now);
        else if (send_setup(m, m->operation, now)) {
            transition(m, SETUP_WAIT, now); m->setup_sent = true; m->arm_rx_glitch_seen = false;
        }
    } else if (m->setup_state == SETUP_WAIT) {
        if (!m->have_peer || (uint32_t)(now-m->peer_ms) > SETUP_HEARTBEAT_MS ||
            (uint32_t)(now-m->state_started_ms) >= (m->operation == INIT ? INIT_TIMEOUT_MS : SETUP_TIMEOUT_MS))
            begin_stop(m, true, now);
    } else if (m->setup_state == SETUP_STREAM) {
        if (!fresh(m, now)) fault_stop(m, MOTOR_STOP_FEEDBACK_TIMEOUT, now);
        else if ((uint32_t)(now-m->progress_ms) >= (m->ack_seen ? m->ack_timeout_ms : m->start_timeout_ms))
            fault_stop(m, m->ack_seen ? MOTOR_STOP_ACK_TIMEOUT : MOTOR_STOP_START_TIMEOUT, now);
        else if (!m->running_seen && (uint32_t)(now-m->state_started_ms) >= m->start_timeout_ms)
            fault_stop(m, MOTOR_STOP_START_TIMEOUT, now);
        else if (fabsf((float)m->peer.rpm_x10 * 0.1f) >=
                 (m->overspeed_braking ? MOTOR_BRAKE_TRIP_RPM : m->trip_rpm)) {
            if (m->overspeed_braking) begin_stop(m, true, now);
            else fault_stop(m, MOTOR_STOP_OVERSPEED, now);
        }
        else if (m->braking && (uint32_t)(now-m->brake_started_ms) >= MOTOR_BRAKE_TIMEOUT_MS)
            fault_stop(m, MOTOR_STOP_BRAKE_TIMEOUT, now);
        if (m->setup_state == SETUP_STREAM && m->braking && m->running_seen && new_feedback) {
            if (fabsf((float)m->peer.rpm_x10 * 0.1f) > MOTOR_BRAKE_ZERO_RPM) {
                m->brake_settling = false;
            } else if (!m->brake_settling) {
                m->brake_settling = true; m->brake_settle_ms = now;
            } else if ((uint32_t)(now-m->brake_settle_ms) >= MOTOR_BRAKE_SETTLE_MS) {
                m->goal = QUERY; begin_stop(m, false, now);
            }
        }
        bool control_due = !m->control_sent || (uint32_t)(now-m->last_send_ms) >= m->control_ms;
#if APP_CONTROL_PHASE_SYNC
        control_due |= m->torque_pending && !m->braking;
#endif
        if (m->setup_state == SETUP_STREAM && !m->tx_mask && control_due) {
            uint32_t failures = m->diag->tx_fail;
            if (!send_control(m, now) && m->diag->tx_fail != failures)
                fault_stop(m, MOTOR_STOP_TX_REJECTED, now);
        }
    }
    if (m->setup_state == SETUP_STOPPING) {
        if (m->stop_acked && new_feedback && m->consumed_count != m->stop_feedback_count && off(m)) {
            m->stop_confirmed = true;
            if (m->goal == CLEAR && !m->fault_latched) transition(m, SETUP_QUERY, now);
            else transition(m, m->fault_latched ? SETUP_FAULT : SETUP_IDLE, now);
        } else if ((uint32_t)(now-m->state_started_ms) >= MOTOR_STOP_TIMEOUT_MS) {
            capture_first_stop(m, now, MOTOR_STOP_CONFIRM_TIMEOUT);
            m->overspeed_stop = false;
#ifdef REAR_UART
            if (m->id == DRIVER_MOTOR_REAR_WHEEL) {
                ++stop_token;
                m->stop_acked = false;
            }
#endif
            m->fault_latched = true; transition(m, SETUP_FAULT, now);
        } else if (!m->setup_sent || (uint32_t)(now-m->last_send_ms) >= 20U) {
            uint8_t empty = 0U;
            if (transmit(m, m->fault_latched && !m->overspeed_stop ? m->estop_id : m->stop_id,
                         &empty, FDCAN_DLC_BYTES_0, now)) m->setup_sent = true;
        }
    }
#ifdef REAR_UART
    if (m->id == DRIVER_MOTOR_REAR_WHEEL && m->setup_state == SETUP_FAULT &&
        m->stop_acked && new_feedback && m->consumed_count != m->stop_feedback_count && off(m))
        m->stop_confirmed = true;
#endif
    /* Keep best-effort shutdown active even if the stop acknowledgement was lost. */
    if (m->setup_state == SETUP_FAULT && !m->stop_confirmed && !m->tx_mask &&
        (uint32_t)(now-m->last_send_ms) >= 20U) {
        uint8_t empty = 0U;
        if (transmit(m, m->estop_id, &empty, FDCAN_DLC_BYTES_0, now)) m->setup_sent = true;
    }
    driver_motor_feedback_t f = {0};
    f.valid = m->have_peer; f.timestamp_ms = m->peer_ms;
    f.speed_rpm = (m->peer.status & SPEED) ? (float)m->peer.rpm_x10 * 0.1f * m->sign : NAN;
    f.fault = m->fault_latched || (m->have_peer && (m->peer.status & FAULT_BITS));
    f.enabled = m->setup_state == SETUP_STREAM && m->running_seen && fresh(m, now) && !f.fault &&
        (m->peer.status & (SESSION | RUN | ALIGNED | SEQUENCE | SPEED | POWERED)) ==
                      (SESSION | RUN | ALIGNED | SEQUENCE | SPEED | POWERED);
    driver_motor_feedback[m->id] = f;
}

static void receive_feedback_frame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *data) {
    if (hdr->Identifier==0x294U) {
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        if (hdr->IdType==FDCAN_STANDARD_ID && hdr->RxFrameType==FDCAN_DATA_FRAME &&
            hdr->FDFormat==FDCAN_CLASSIC_CAN && hdr->BitRateSwitch==FDCAN_BRS_OFF &&
            hdr->DataLength==FDCAN_DLC_BYTES_8 && trace.state==1U && trace.sent &&
            get16(data)==trace.token && (get16(data+2)==trace.word || get16(data+2)==0xfffdU)) {
            trace.value=get32(data+4); trace.state=get16(data+2)==0xfffdU ? 3U : 2U;
        }
        __set_PRIMASK(mask); return;
    }
    motor_context_t *m = NULL;
    for (unsigned node = 0; node < DRIVER_MOTOR_COUNT; ++node) {
        if (motors[node].configured && hdr->Identifier >= motors[node].feedback_id &&
            hdr->Identifier <= motors[node].feedback_id + 2U) { m = &motors[node]; break; }
    }
    if (!m) { ++driver_motor_diag.rx_bad; return; }
    if (hdr->Identifier < m->feedback_id || hdr->Identifier > m->feedback_id+2U ||
        hdr->IdType != FDCAN_STANDARD_ID || hdr->RxFrameType != FDCAN_DATA_FRAME ||
        hdr->FDFormat != FDCAN_CLASSIC_CAN || hdr->BitRateSwitch != FDCAN_BRS_OFF || hdr->DataLength != FDCAN_DLC_BYTES_8) {
        ++m->diag->rx_bad; return;
    }
    uint32_t now = HAL_GetTick();
    if (!foc_feedback_receive(&m->cache, hdr->Identifier - m->feedback_id, data, now))
        return;
    uint32_t mask = __get_PRIMASK(); __disable_irq();
#if APP_BALANCE_LATENCY
    if (latency.observe_ack && m->id == DRIVER_MOTOR_REACTION_WHEEL && (m->cache.sample.status & SEQUENCE)) {
        uint16_t seq = m->cache.sample.applied_control_sequence;
        unsigned i = latency.ack_slot[(uint8_t)seq];
        driver_motor_latency_t *r = &latency.rows[i];
        if (i < latency.count && r->sequence == seq && r->session == m->setup_sequence &&
            r->request_to_ack_us == UINT16_MAX) {
            uint32_t us = (DWT->CYCCNT - r->request_cycle) / 170U;
            if (us < UINT16_MAX) r->request_to_ack_us = (uint16_t)us;
        }
    }
#endif
    m->received = m->cache.sample; m->received_ms = now; ++m->received_count; ++m->diag->rx_valid;
    __set_PRIMASK(mask);
}

#ifdef REAR_UART
void RearSerialBadFrame(void) { ++rear_diag.rx_bad; }
void RearSerialReceive(unsigned id, const uint8_t *data, unsigned len) {
    motor_context_t *m=&motors[DRIVER_MOTOR_REAR_WHEEL];
    if (!initialized || !m->configured) return;
    if (id==REAR_STOP_ACK && len==4) {
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        if (get32(data)==stop_token && m->setup_sent && !m->stop_acked &&
            (m->setup_state==SETUP_STOPPING || m->setup_state==SETUP_FAULT)) {
            m->stop_feedback_count=m->received_count;
            m->stop_acked=true;
        }
        __set_PRIMASK(mask);
    } else if (id==REAR_PHASE_INFO && len==16) {
        memcpy(phase_partial,data,16);
        phase_waiting=true;
    } else if (id==REAR_PHASE_DETAIL && len==12) {
        if (!phase_waiting || data[0]!=phase_partial[3]) return;
        phase_waiting=false;
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        memcpy((void *)phase_info,phase_partial,16);
        memcpy((void *)(phase_info+16),data,12);
        phase_ms=HAL_GetTick(); phase_seen=true;
        __set_PRIMASK(mask);
    } else if (len==8 && id>=0x291 && id<=0x294) {
        FDCAN_RxHeaderTypeDef hdr={.Identifier=id,.IdType=FDCAN_STANDARD_ID,.RxFrameType=FDCAN_DATA_FRAME,
            .DataLength=FDCAN_DLC_BYTES_8,.FDFormat=FDCAN_CLASSIC_CAN,.BitRateSwitch=FDCAN_BRS_OFF};
        receive_feedback_frame(&hdr,data);
    } else RearSerialBadFrame();
}
bool driver_motor_rear_phase(uint8_t data[28],uint32_t *age) {
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    bool valid=phase_seen;
    memcpy(data,(const void *)phase_info,28); *age=HAL_GetTick()-phase_ms;
    __set_PRIMASK(mask);
    return valid;
}
#endif
void driver_motor_rx(uint32_t flags) {
    if (flags & (FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF |
                 FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_RAM_ACCESS_FAILURE)) driver_motor_error();
    for (unsigned i = 0U; i < 6U && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0); ++i) {
        FDCAN_RxHeaderTypeDef h; uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, data) != HAL_OK) {
            driver_motor_error();
            break;
        }
#ifdef REAR_UART
        if (h.Identifier >= 0x291U && h.Identifier<=REAR_PHASE_DETAIL) continue;
#endif
        receive_feedback_frame(&h,data);
    }
}
void driver_motor_error(void) {
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        if (!motors[i].configured) continue;
#ifdef REAR_UART
        if (i==DRIVER_MOTOR_REAR_WHEEL) continue;
#endif
        motors[i].rx_error = true; ++motors[i].diag->can_errors;
    }
}
void driver_motor_can_error(uint32_t flags) {
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    uint32_t error = hfdcan1.ErrorCode, psr = hfdcan1.Instance->PSR, ecr = hfdcan1.Instance->ECR;
    uint32_t protocol = HAL_FDCAN_ERROR_PROTOCOL_ARBT | HAL_FDCAN_ERROR_PROTOCOL_DATA;
    if (!(psr & FDCAN_PSR_BO)) flags &= ~FDCAN_IT_BUS_OFF;
    if (!(psr & FDCAN_PSR_EP)) flags &= ~FDCAN_IT_ERROR_PASSIVE;
    bool bus_fault = (psr & (FDCAN_PSR_EP | FDCAN_PSR_BO)) != 0U;
    bool tolerable = !bus_fault;
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        motor_context_t *m = &motors[i];
        if (!m->configured) continue;
#ifdef REAR_UART
        if (i==DRIVER_MOTOR_REAR_WHEEL) continue;
#endif
        bool arm_glitch = m->setup_state == SETUP_WAIT && m->operation == ARM && !m->arm_rx_glitch_seen &&
            (uint32_t)(HAL_GetTick()-m->state_started_ms) <= 20U && flags == 0U &&
            error == HAL_FDCAN_ERROR_PROTOCOL_ARBT && (psr & 7U) == 1U && !bus_fault &&
            (ecr & 0xFFU) == 0U && ((ecr >> 8) & 0x7FU) <= 1U;
        bool idle_protocol = (m->setup_state == SETUP_IDLE || (m->setup_state == SETUP_QUERY && m->goal == QUERY)) &&
            !bus_fault && !(error & ~protocol) &&
            !(flags & ~(FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR));
        if (arm_glitch) {
            m->arm_rx_glitch_seen = true; memset(&m->cache, 0, sizeof(m->cache));
        } else if (!idle_protocol) tolerable = false;
    }
    /* A reset glitch is never ignored while the other node is driving. */
    if (!tolerable && (flags || error || bus_fault)) driver_motor_error();
    hfdcan1.ErrorCode = 0U;
    __set_PRIMASK(mask);
}
bool driver_motor_clear_fault_for(driver_motor_id_t id) {
    motor_context_t *m = motor(id);
    if (!m) return false;
    if (!initialized || m->enable_requested ||
        (m->setup_state != SETUP_FAULT && m->setup_state != SETUP_IDLE)) return false;
    /* The peer's CLEAR discards alignment even when it has no fault. Avoid it
     * for a host-only stop, but only after fresh STOP confirmation, low speed,
     * valid alignment, and with no CAN or FOC error. Never auto-restart. */
    if (id == DRIVER_MOTOR_REACTION_WHEEL && (!m->fault_latched || m->overspeed_stop) &&
        !m->rx_error && !hfdcan1.ErrorCode &&
        !(hfdcan1.Instance->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP))) {
        /* Lack of feedback is a reason to wait, not to issue destructive CLEAR. */
        if (!fresh(m, HAL_GetTick())) return false;
        if ((m->peer.status & ALIGNED) && !(m->peer.status & FAULT_BITS)) {
            if (!driver_motor_stopped_for(id) || !near_stopped(m)) return false;
            /* STOP is processed before queued torque frames by the real FOC.
             * Those frames set REJECTED even though the motor is healthy and
             * aligned. Only after confirmed output-off may we ignore that bit;
             * the next explicit ARM clears it. Active-stream checks stay strict. */
            m->fault_latched = m->overspeed_stop = false;
            m->diag->first_stop = (driver_motor_stop_diag_t){0};
            m->goal = QUERY; transition(m, SETUP_IDLE, HAL_GetTick());
            driver_motor_feedback[id].fault = false;
            return true;
        }
    }
    /* Bus-off sets CCCR.INIT without stopping the HAL handle. Clear only INIT
     * to request CAN's hardware recovery sequence; configuration stays intact.
     * Never call HAL_FDCAN_Stop here: its SysTick-based polling cannot time out
     * while the control request holds PRIMASK. STOP/CLEAR still require fresh
     * acknowledgements and use the existing driver deadlines. */
#ifdef REAR_UART
    if (id!=DRIVER_MOTOR_REAR_WHEEL) {
#endif
    if (hfdcan1.Instance->PSR & FDCAN_PSR_BO) {
        if (hfdcan1.Instance->CCCR & (FDCAN_CCCR_CSR | FDCAN_CCCR_CSA)) return false;
        hfdcan1.Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
    hfdcan1.ErrorCode = 0U;
#ifdef REAR_UART
    }
#endif
    m->rx_error = false; m->fault_latched = false;
    m->diag->first_stop = (driver_motor_stop_diag_t){0};
    m->goal = CLEAR; begin_stop(m, false, HAL_GetTick());
    return true;
}
bool driver_motor_estop(void) {
    if (!initialized) return false;
    for (unsigned i = 0; i < DRIVER_MOTOR_COUNT; ++i) {
        motor_context_t *m = &motors[i];
        if (m->configured) { m->goal = QUERY; begin_stop(m, true, HAL_GetTick()); }
    }
    return true;
}
void driver_motor_get_diag_for(driver_motor_id_t id, driver_motor_diag_t *diag) {
    if (!diag) return;
    motor_context_t *m = motor(id);
    if (!m) { memset(diag, 0, sizeof(*diag)); diag->ack_age_ms = UINT32_MAX; return; }
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    *diag = *m->diag; diag->setup_state = (uint32_t)m->setup_state;
    diag->ack_age_ms = initialized && m->setup_state == SETUP_STREAM && m->ack_seen ?
        (uint32_t)(HAL_GetTick() - m->progress_ms) : UINT32_MAX;
    if (initialized) {
        diag->protocol_status = hfdcan1.Instance->PSR; diag->error_counters = hfdcan1.Instance->ECR;
        diag->tx_pending = hfdcan1.Instance->TXBRP; diag->tx_occurred = hfdcan1.Instance->TXBTO;
        diag->hal_error = hfdcan1.ErrorCode;
    }
    __set_PRIMASK(mask);
}

bool driver_motor_stopped(void) { return driver_motor_stopped_for(DRIVER_MOTOR_REACTION_WHEEL); }

bool driver_motor_prepared(void) { return driver_motor_prepared_for(DRIVER_MOTOR_REACTION_WHEEL); }

bool driver_motor_busy(void) { return driver_motor_busy_for(DRIVER_MOTOR_REACTION_WHEEL); }

bool driver_motor_prepare(void) { return driver_motor_prepare_for(DRIVER_MOTOR_REACTION_WHEEL); }

bool driver_motor_clear_fault(void) { return driver_motor_clear_fault_for(DRIVER_MOTOR_REACTION_WHEEL); }

void driver_motor_get_diag(driver_motor_diag_t *diag) { driver_motor_get_diag_for(DRIVER_MOTOR_REACTION_WHEEL, diag); }
