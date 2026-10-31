#include "driver_motor.h"
#include "config.h"
#include "app_debug.h"
#include "fdcan.h"
#include "foc_can_feedback.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define COMMAND_ID 0x203U
#define SETUP_ID 0x202U
#define FEEDBACK_ID 0x281U
#define STOP_ID 0x081U
#define ESTOP_ID 0x080U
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
#define OK 3U
#define TX_TIMEOUT_MS 4U
#define SETUP_TIMEOUT_MS 1000U
#define INIT_TIMEOUT_MS 40000U
#define SETUP_HEARTBEAT_MS 100U

_Static_assert(MOTOR_RUN_ILIMIT_MA >= 50U && MOTOR_RUN_ILIMIT_MA <= 50000U,
               "Supported FOC run current limit is 50..50000 mA");
_Static_assert(MOTOR_RUN_ILIMIT_MA <= (uint32_t)INT16_MAX * 2U,
               "Protocol v4 current must fit int16 2 mA units");
_Static_assert(MOTOR_IQ_SLEW_MA_S == 0U ||
               (MOTOR_IQ_SLEW_MA_S >= 100U && MOTOR_IQ_SLEW_MA_S <= 250000U),
               "FOC protocol slew is 0 or 100..250000 mA/s");

typedef enum { SETUP_QUERY, SETUP_IDLE, SETUP_SEND, SETUP_WAIT,
               SETUP_STREAM, SETUP_STOPPING, SETUP_FAULT } setup_state_t;
volatile driver_motor_feedback_t driver_motor_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_protocol_feedback_t driver_motor_protocol_feedback[DRIVER_MOTOR_COUNT];
volatile driver_motor_diag_t driver_motor_diag;
static setup_state_t setup_state;
static bool initialized, fault_latched, enable_requested, ack_seen, running_seen;
static bool setup_sent, stop_confirmed, stop_acked, arm_rx_glitch_seen;
static volatile bool rx_error;
static uint8_t operation, goal;
static uint16_t setup_sequence, control_sequence, ack_sequence;
static uint32_t state_started_ms, last_send_ms, progress_ms, last_tick_ms;
static uint32_t tx_mask, tx_started_ms, stop_feedback_count;
static float torque_request_nm;
static foc_feedback_assembler_t assembler;
/* RX only publishes a mailbox. TIM7 owns all transactions and public status.
 * Mask the short mailbox copy: TIM7 has higher priority than FDCAN RX. */
static volatile driver_motor_protocol_feedback_t received;
static volatile uint32_t received_ms, received_count;
static uint32_t consumed_count;
static driver_motor_protocol_feedback_t peer;
static uint32_t peer_ms;
static bool have_peer;

static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static bool fresh(uint32_t now) { return have_peer && (uint32_t)(now-peer_ms) <= MOTOR_TIMEOUT_MS; }
static bool off(void) {
    return !(peer.status & (SESSION | RUN | POWERED)) && peer.init_phase == 0U &&
           peer.setup_result != 1U && peer.setup_result != 2U;
}
static bool near_stopped(void) {
    return (peer.status & SPEED) &&
           fabsf((float)peer.rpm_x10 * 0.1f) < WHEEL_ARM_SPEED_RPM;
}
static void transition(setup_state_t state, uint32_t now) {
    setup_state = state; state_started_ms = now; setup_sent = false;
    driver_motor_diag.setup_state = (uint32_t)state;
}
static void capture_first_stop(uint32_t now, driver_motor_stop_reason_t reason) {
    if (driver_motor_diag.first_stop.valid) return;
    driver_motor_diag.first_stop = (driver_motor_stop_diag_t){
        .valid = 1U, .timestamp_ms = now, .state = (uint32_t)setup_state,
        .state_age_ms = now - state_started_ms,
        .feedback_age_ms = have_peer ? now - peer_ms : UINT32_MAX,
        .reason = reason, .ack_age_ms = now - progress_ms,
        .iq_cmd_ma = driver_motor_diag.last_control_iq_ma,
        .tx_sequence = driver_motor_diag.last_control_sequence,
        .request_sequence = driver_motor_diag.request_sequence,
        .request_operation = driver_motor_diag.request_operation,
        .goal = goal, .peer = peer
    };
    app_debug_motor_stop();
}
static void begin_stop(bool emergency, uint32_t now) {
    if (emergency) capture_first_stop(now, MOTOR_STOP_OTHER);
    if (emergency) fault_latched = true;
    enable_requested = false; torque_request_nm = 0.0f; ack_seen = running_seen = false;
    driver_motor_feedback[0].enabled = false;
    if (setup_state == SETUP_STOPPING) return;
    stop_confirmed = stop_acked = false;
    transition(SETUP_STOPPING, now);
    /* Abort any queued old target before submitting the urgent stop. */
    if (tx_mask) (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, tx_mask);
}
static void fault_stop(driver_motor_stop_reason_t reason, uint32_t now) {
    capture_first_stop(now, reason);
    begin_stop(true, now);
}
static bool transmit(uint32_t id, const uint8_t *data, uint32_t length, uint32_t now) {
    if (tx_mask || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) return false;
    FDCAN_TxHeaderTypeDef h = {0};
    h.Identifier = id; h.IdType = FDCAN_EXTENDED_ID; h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = length; h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF; h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data) != HAL_OK) {
        ++driver_motor_diag.tx_fail; return false;
    }
    tx_mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    tx_started_ms = now; last_send_ms = now;
    if (id == SETUP_ID) ++driver_motor_diag.tx_setup;
    else if (id == COMMAND_ID) ++driver_motor_diag.tx_control;
    else ++driver_motor_diag.tx_stop;
    return true;
}
static bool send_setup(uint8_t op, uint32_t now) {
    uint32_t limit = (op == INIT || op == ARM) ? MOTOR_RUN_ILIMIT_MA : 0U;
    uint8_t data[8] = {op, FOC_CAN_PROTOCOL_VERSION, (uint8_t)setup_sequence, (uint8_t)(setup_sequence >> 8),
        (uint8_t)limit, (uint8_t)(limit >> 8), (uint8_t)(limit >> 16), (uint8_t)(limit >> 24)};
    if (!transmit(SETUP_ID, data, FDCAN_DLC_BYTES_8, now)) return false;
    driver_motor_diag.request_sequence = setup_sequence;
    driver_motor_diag.request_operation = op;
    return true;
}
static bool send_control(uint32_t now) {
    /* No balance torque until a zero-Iq command has actually been accepted. */
    float current = running_seen ? torque_request_nm * MOTOR_IQ_MA_PER_NM * MOTOR_REACTION_SIGN : 0.0f;
    current = fmaxf(-(float)MOTOR_RUN_ILIMIT_MA, fminf((float)MOTOR_RUN_ILIMIT_MA, current));
    int16_t iq = (int16_t)(current * 0.5f); /* v4: 2 mA/unit, toward zero. */
    uint8_t data[8] = {(uint8_t)iq, (uint8_t)((uint16_t)iq >> 8),
        (uint8_t)MOTOR_IQ_SLEW_MA_S, (uint8_t)(MOTOR_IQ_SLEW_MA_S >> 8),
        (uint8_t)(MOTOR_IQ_SLEW_MA_S >> 16), (uint8_t)(MOTOR_IQ_SLEW_MA_S >> 24),
        (uint8_t)control_sequence, (uint8_t)(control_sequence >> 8)};
    if (!transmit(COMMAND_ID, data, FDCAN_DLC_BYTES_8, now)) return false;
    driver_motor_diag.last_control_iq_ma = (int32_t)iq * 2;
    driver_motor_diag.last_control_sequence = control_sequence;
    ++control_sequence;
    return true;
}
static void handle_feedback(uint32_t now) {
    if (setup_state == SETUP_WAIT && operation != CLEAR && (peer.status & FAULT_BITS)) {
        begin_stop(true, now); return;
    }
    if (setup_state == SETUP_IDLE && !off()) {
        /* A reset/reconnected peer or another controller cannot start output
         * behind the application's STOP state. */
        goal = QUERY; begin_stop(true, now); return;
    }
    if (setup_state == SETUP_QUERY && setup_sent) {
        setup_sequence = (uint16_t)(peer.setup_sequence + 1U);
        if (!off()) { goal = QUERY; begin_stop(false, now); return; }
        if (goal == QUERY) { stop_confirmed = true; transition(SETUP_IDLE, now); return; }
        if (goal != CLEAR && (peer.status & FAULT_BITS)) { begin_stop(true, now); return; }
        if (goal == ARM && (!(peer.status & ALIGNED) || !near_stopped())) {
            begin_stop(true, now); return;
        }
        operation = goal; transition(SETUP_SEND, now);
    } else if (setup_state == SETUP_WAIT && peer.setup_operation == operation &&
               peer.setup_sequence == setup_sequence) {
        if (peer.setup_result >= 4U) { begin_stop(true, now); return; }
        if (peer.setup_result != OK) return;
        bool valid = !(peer.status & (FAULT_BITS | RUN | POWERED)) && peer.init_phase == 0U;
        if (operation == CLEAR) valid = valid && !(peer.status & SESSION);
        else valid = valid && (peer.status & ALIGNED) && peer.ilimit_ma == MOTOR_RUN_ILIMIT_MA &&
                             ((operation == ARM) == ((peer.status & SESSION) != 0U));
        if (!valid) { begin_stop(true, now); return; }
        if (operation == ARM) {
            if (!near_stopped()) { begin_stop(true, now); return; }
            control_sequence = (uint16_t)(peer.applied_control_sequence + 1U);
            ack_sequence = peer.applied_control_sequence;
            ack_seen = running_seen = false; progress_ms = now;
            transition(SETUP_STREAM, now);
        } else {
            stop_confirmed = true;
            transition(SETUP_IDLE, now); /* INIT never automatically proceeds to ARM. */
        }
    } else if (setup_state == SETUP_STREAM) {
        uint16_t advance = (uint16_t)(peer.applied_control_sequence - ack_sequence);
        uint16_t submitted = (uint16_t)(control_sequence - 1U - ack_sequence);
        if ((peer.status & SEQUENCE) && advance != 0U && advance < 0x8000U && advance <= submitted) {
            ack_sequence = peer.applied_control_sequence; ack_seen = true; progress_ms = now;
        }
        uint16_t required = SESSION | ALIGNED | SPEED;
        /* A first accepted command precedes v22d's 20 ms power-stage delay.
         * Keep zero current throughout that bounded startup window. */
        if (ack_seen && (peer.status & (RUN | POWERED | SEQUENCE)) == (RUN | POWERED | SEQUENCE))
            running_seen = true;
        if (running_seen) required |= RUN | POWERED | SEQUENCE;
        if ((peer.status & (FAULT_BITS | REJECTED)) || (peer.status & required) != required ||
            peer.ilimit_ma != MOTOR_RUN_ILIMIT_MA || peer.init_phase) begin_stop(true, now);
    }
}

bool driver_motor_init(const driver_motor_config_t config[DRIVER_MOTOR_COUNT]) {
    if (!config || (config[0].command_can_id && config[0].command_can_id != COMMAND_ID) ||
        (config[0].feedback_can_id && config[0].feedback_can_id != FEEDBACK_ID) ||
        !isfinite(MOTOR_IQ_MA_PER_NM) || MOTOR_IQ_MA_PER_NM <= 0.0f) return false;
    initialized = false;
    memset((void *)driver_motor_feedback, 0, sizeof(driver_motor_feedback));
    memset((void *)driver_motor_protocol_feedback, 0, sizeof(driver_motor_protocol_feedback));
    memset((void *)&driver_motor_diag, 0, sizeof(driver_motor_diag));
    memset(&assembler, 0, sizeof(assembler));
    received = (driver_motor_protocol_feedback_t){0}; peer = received;
    received_ms = received_count = consumed_count = tx_mask = 0U;
    have_peer = rx_error = fault_latched = enable_requested = ack_seen = running_seen = false;
    stop_confirmed = stop_acked = arm_rx_glitch_seen = false;
    torque_request_nm = 0.0f; setup_sequence = control_sequence = ack_sequence = 0U;
    goal = QUERY; operation = QUERY;
    last_tick_ms = HAL_GetTick(); transition(SETUP_QUERY, last_tick_ms);
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_EXTENDED_ID; filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = FEEDBACK_ID; filter.FilterID2 = FEEDBACK_ID + 2U;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan1,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
            FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR |
            FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RAM_ACCESS_FAILURE, 0U) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return false;
    initialized = true;
    return true;
}
bool driver_motor_stopped(void) {
    return initialized && stop_confirmed && fresh(HAL_GetTick()) && off() &&
           (setup_state == SETUP_IDLE || setup_state == SETUP_FAULT);
}
bool driver_motor_prepared(void) {
    return driver_motor_stopped() && !fault_latched && !(peer.status & FAULT_BITS) &&
           (peer.status & ALIGNED);
}
bool driver_motor_busy(void) {
    return initialized && setup_state != SETUP_IDLE && setup_state != SETUP_FAULT;
}
bool driver_motor_prepare(void) {
    if (!driver_motor_stopped() || fault_latched || (peer.status & FAULT_BITS)) return false;
    goal = INIT; transition(SETUP_QUERY, HAL_GetTick()); return true;
}
bool driver_motor_enable(driver_motor_id_t id, bool enable) {
    if (!initialized || id >= DRIVER_MOTOR_COUNT) return false;
    if (id == DRIVER_MOTOR_REAR_WHEEL) return !enable;
    if (!enable) {
        goal = QUERY;
        if (!driver_motor_stopped()) begin_stop(false, HAL_GetTick());
        return true;
    }
    if (enable_requested) return !fault_latched;
    if (!driver_motor_prepared() || !near_stopped()) return false;
    enable_requested = true; stop_confirmed = false;
    torque_request_nm = 0.0f; goal = ARM;
    transition(SETUP_QUERY, HAL_GetTick()); return true;
}
bool driver_motor_set_torque(driver_motor_id_t id, float torque_nm) {
    if (!initialized || id != DRIVER_MOTOR_REACTION_WHEEL || !isfinite(torque_nm)) return false;
    torque_request_nm = fmaxf(-MOTOR_TORQUE_LIMIT_NM, fminf(MOTOR_TORQUE_LIMIT_NM, torque_nm));
    return true;
}
bool driver_motor_set_speed(driver_motor_id_t id, float speed_rpm) {
    return initialized && id == DRIVER_MOTOR_REAR_WHEEL && speed_rpm == 0.0f;
}

void driver_motor_tick(void) {
    if (!initialized) return;
    uint32_t now = HAL_GetTick();
    bool new_feedback = received_count != consumed_count;
    if (new_feedback) {
        peer = received; peer_ms = received_ms; consumed_count = received_count; have_peer = true;
        driver_motor_protocol_feedback[0] = peer;
    }
    if (rx_error || (setup_state == SETUP_STREAM && (uint32_t)(now-last_tick_ms) > 10U)) {
        driver_motor_stop_reason_t reason = rx_error ? MOTOR_STOP_CAN_ERROR : MOTOR_STOP_SCHEDULER_GAP;
        rx_error = false; goal = QUERY; fault_stop(reason, now);
    }
    last_tick_ms = now;
    /* One outstanding hardware request; no backlog of old torque commands. */
    if (tx_mask) {
        if (!HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, tx_mask)) {
            bool ack = (hfdcan1.Instance->TXBTO & tx_mask) != 0U;
            tx_mask = 0U;
            if (setup_state == SETUP_STOPPING && setup_sent && ack && !stop_acked) {
                stop_acked = true; stop_feedback_count = consumed_count;
            } else if (!ack && setup_state != SETUP_STOPPING && setup_state != SETUP_FAULT) {
                ++driver_motor_diag.tx_fail; goal = QUERY; fault_stop(MOTOR_STOP_TX_REJECTED, now);
            }
        } else if ((uint32_t)(now-tx_started_ms) >= TX_TIMEOUT_MS) {
            ++driver_motor_diag.tx_fail;
            (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, tx_mask);
            goal = QUERY; fault_stop(MOTOR_STOP_TX_TIMEOUT, now);
        }
    }
    if (new_feedback && setup_state != SETUP_STOPPING && setup_state != SETUP_FAULT)
        handle_feedback(now);
    if (setup_state == SETUP_QUERY) {
        if ((uint32_t)(now-state_started_ms) >= SETUP_TIMEOUT_MS) begin_stop(true, now);
        else if (!setup_sent || (uint32_t)(now-last_send_ms) >= 100U)
            setup_sent = send_setup(QUERY, now) || setup_sent;
    } else if (setup_state == SETUP_SEND) {
        if ((uint32_t)(now-state_started_ms) >= SETUP_TIMEOUT_MS) begin_stop(true, now);
        else if (send_setup(operation, now)) {
            transition(SETUP_WAIT, now); setup_sent = true; arm_rx_glitch_seen = false;
        }
    } else if (setup_state == SETUP_WAIT) {
        if (!have_peer || (uint32_t)(now-peer_ms) > SETUP_HEARTBEAT_MS ||
            (uint32_t)(now-state_started_ms) >= (operation == INIT ? INIT_TIMEOUT_MS : SETUP_TIMEOUT_MS))
            begin_stop(true, now);
    } else if (setup_state == SETUP_STREAM) {
        if (!fresh(now)) fault_stop(MOTOR_STOP_FEEDBACK_TIMEOUT, now);
        else if ((uint32_t)(now-progress_ms) >= (ack_seen ? MOTOR_ACK_TIMEOUT_MS : MOTOR_START_TIMEOUT_MS))
            fault_stop(ack_seen ? MOTOR_STOP_ACK_TIMEOUT : MOTOR_STOP_START_TIMEOUT, now);
        else if (!running_seen && (uint32_t)(now-state_started_ms) >= MOTOR_START_TIMEOUT_MS)
            fault_stop(MOTOR_STOP_START_TIMEOUT, now);
        else if (fabsf((float)peer.rpm_x10 * 0.1f) >= WHEEL_TRIP_SPEED_RPM)
            fault_stop(MOTOR_STOP_OVERSPEED, now);
        else if (!tx_mask && !send_control(now)) fault_stop(MOTOR_STOP_TX_REJECTED, now);
    }
    if (setup_state == SETUP_STOPPING) {
        if (stop_acked && new_feedback && consumed_count != stop_feedback_count && off()) {
            stop_confirmed = true;
            if (goal == CLEAR && !fault_latched) transition(SETUP_QUERY, now);
            else transition(fault_latched ? SETUP_FAULT : SETUP_IDLE, now);
        } else if ((uint32_t)(now-state_started_ms) >= MOTOR_STOP_TIMEOUT_MS) {
            capture_first_stop(now, MOTOR_STOP_CONFIRM_TIMEOUT);
            fault_latched = true; transition(SETUP_FAULT, now);
        } else if (!setup_sent || (uint32_t)(now-last_send_ms) >= 20U) {
            uint8_t empty = 0U;
            if (transmit(fault_latched ? ESTOP_ID : STOP_ID, &empty, FDCAN_DLC_BYTES_0, now)) setup_sent = true;
        }
    }
    /* Keep best-effort shutdown active even if the stop acknowledgement was lost. */
    if (setup_state == SETUP_FAULT && !stop_confirmed && !tx_mask &&
        (uint32_t)(now-last_send_ms) >= 20U) {
        uint8_t empty = 0U;
        (void)transmit(ESTOP_ID, &empty, FDCAN_DLC_BYTES_0, now);
    }
    driver_motor_feedback_t f = {0};
    f.valid = have_peer; f.timestamp_ms = peer_ms;
    f.speed_rpm = (peer.status & SPEED) ? (float)peer.rpm_x10 * 0.1f * MOTOR_REACTION_SIGN : NAN;
    f.fault = fault_latched || (have_peer && (peer.status & FAULT_BITS));
    f.enabled = setup_state == SETUP_STREAM && running_seen && fresh(now) && !f.fault &&
        (peer.status & (SESSION | RUN | ALIGNED | SEQUENCE | SPEED | POWERED)) ==
                      (SESSION | RUN | ALIGNED | SEQUENCE | SPEED | POWERED);
    driver_motor_feedback[0] = f;
}

void driver_motor_rx(uint32_t flags) {
    if (flags & (FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF |
                 FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_RAM_ACCESS_FAILURE)) driver_motor_error();
    for (unsigned i = 0U; i < 3U && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0); ++i) {
        FDCAN_RxHeaderTypeDef h; uint8_t data[64], payload[FOC_FEEDBACK_BYTES];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, data) != HAL_OK) {
            driver_motor_error();
            break;
        }
        if (h.Identifier < FEEDBACK_ID || h.Identifier > FEEDBACK_ID+2U ||
            h.IdType != FDCAN_EXTENDED_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN || h.BitRateSwitch != FDCAN_BRS_OFF || h.DataLength != FDCAN_DLC_BYTES_8) {
            ++driver_motor_diag.rx_bad; continue;
        }
        uint32_t now = HAL_GetTick();
        if (!foc_feedback_push(&assembler, (uint8_t)(h.Identifier-FEEDBACK_ID), data, now, payload)) continue;
        driver_motor_protocol_feedback_t p = {
            .iq_ma = (int32_t)(int16_t)get16(payload) * 2, .vq_mv = (int16_t)get16(payload+2),
            .applied_control_sequence = get16(payload+4), .status = get16(payload+6),
            .rpm_x10 = (int32_t)get32(payload+8), .setup_operation = payload[12],
            .setup_result = payload[13], .setup_sequence = get16(payload+14),
            .init_phase = payload[16], .ilimit_ma = get16(payload+17), .vbus_mv = get16(payload+19)
        };
        uint32_t mask = __get_PRIMASK(); __disable_irq();
        received = p; received_ms = now; ++received_count; ++driver_motor_diag.rx_valid;
        __set_PRIMASK(mask);
    }
}
void driver_motor_error(void) { rx_error = true; ++driver_motor_diag.can_errors; }
void driver_motor_can_error(uint32_t flags) {
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    uint32_t error = hfdcan1.ErrorCode, psr = hfdcan1.Instance->PSR, ecr = hfdcan1.Instance->ECR;
    uint32_t protocol = HAL_FDCAN_ERROR_PROTOCOL_ARBT | HAL_FDCAN_ERROR_PROTOCOL_DATA;
    /* These IRQs report both entering and leaving the error state. Recovery
     * must not be mistaken for a new fault that cancels explicit CLEAR. */
    if (!(psr & FDCAN_PSR_BO)) flags &= ~FDCAN_IT_BUS_OFF;
    if (!(psr & FDCAN_PSR_EP)) flags &= ~FDCAN_IT_ERROR_PASSIVE;
    bool bus_fault = (psr & (FDCAN_PSR_EP | FDCAN_PSR_BO)) != 0U;
    /* Same narrow, bench-proven v22d ARM reset exception as app_foc_test.
     * Do not tolerate repeated glitches, TX errors or missing ARM OK. */
    bool arm_glitch = setup_state == SETUP_WAIT && operation == ARM && !arm_rx_glitch_seen &&
        (uint32_t)(HAL_GetTick()-state_started_ms) <= 20U && flags == 0U &&
        error == HAL_FDCAN_ERROR_PROTOCOL_ARBT && (psr & 7U) == 1U && !bus_fault &&
        (ecr & 0xFFU) == 0U && ((ecr >> 8) & 0x7FU) <= 1U;
    bool idle_protocol = (setup_state == SETUP_IDLE || (setup_state == SETUP_QUERY && goal == QUERY)) &&
        !bus_fault && !(error & ~protocol) &&
        !(flags & ~(FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR));
    if (arm_glitch) {
        arm_rx_glitch_seen = true;
        memset(&assembler, 0, sizeof(assembler));
    } else if (!idle_protocol && (flags || error || bus_fault)) driver_motor_error();
    hfdcan1.ErrorCode = 0U; /* Consume HAL's latched bits once. */
    __set_PRIMASK(mask);
}
bool driver_motor_clear_fault(void) {
    if (!initialized || enable_requested ||
        (setup_state != SETUP_FAULT && setup_state != SETUP_IDLE)) return false;
    /* Bus-off sets CCCR.INIT without stopping the HAL handle. Clear only INIT
     * to request CAN's hardware recovery sequence; configuration stays intact.
     * Never call HAL_FDCAN_Stop here: its SysTick-based polling cannot time out
     * while the control request holds PRIMASK. STOP/CLEAR still require fresh
     * acknowledgements and use the existing driver deadlines. */
    if (hfdcan1.Instance->PSR & FDCAN_PSR_BO) {
        if (hfdcan1.Instance->CCCR & (FDCAN_CCCR_CSR | FDCAN_CCCR_CSA)) return false;
        hfdcan1.Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
    hfdcan1.ErrorCode = 0U; rx_error = false; fault_latched = false;
    driver_motor_diag.first_stop = (driver_motor_stop_diag_t){0};
    goal = CLEAR; begin_stop(false, HAL_GetTick());
    return true;
}
bool driver_motor_estop(void) {
    if (!initialized) return false;
    goal = QUERY; begin_stop(true, HAL_GetTick()); return true;
}
void driver_motor_get_diag(driver_motor_diag_t *diag) {
    if (!diag) return;
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    *diag = driver_motor_diag; diag->setup_state = (uint32_t)setup_state;
    diag->ack_age_ms = initialized && setup_state == SETUP_STREAM && ack_seen ?
        (uint32_t)(HAL_GetTick() - progress_ms) : UINT32_MAX;
    if (initialized) {
        diag->protocol_status = hfdcan1.Instance->PSR; diag->error_counters = hfdcan1.Instance->ECR;
        diag->tx_pending = hfdcan1.Instance->TXBRP; diag->tx_occurred = hfdcan1.Instance->TXBTO;
        diag->hal_error = hfdcan1.ErrorCode;
    }
    __set_PRIMASK(mask);
}
