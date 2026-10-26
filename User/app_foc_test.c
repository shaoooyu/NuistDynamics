#include "app_foc_test.h"
#include "config.h"

#if APP_FOC_CURRENT_TEST
#include "driver_uart.h"
#include "fdcan.h"
#include "foc_can_feedback.h"

#define COMMAND_ID                   0x201U
#define SETUP_ID                     0x202U
#define FEEDBACK_ID                  0x281U
#define STOP_ID                      0x081U
#define ESTOP_ID                     0x080U

#define FEEDBACK_TIMEOUT_MS          50U
#define STOP_TIMEOUT_MS              20U
#define STOP_FEEDBACK_TIMEOUT_MS     50U
#define SETUP_HEARTBEAT_TIMEOUT_MS   100U
#define ARM_CAN_RESET_WINDOW_MS      20U
#define INIT_TIMEOUT_MS              32000U
#define SETUP_TIMEOUT_MS             1000U
#define QUERY_RETRY_MS               100U
#define TX_TIMEOUT_MS                4U
#define TICK_MAX_GAP_MS              10U
#define STATUS_PERIOD_MS             100U

#define SESSION_FLAG                 0x01U
#define RUN_FLAG                     0x02U
#define ALIGNED_FLAG                 0x04U
#define FAULT_FLAG                   0x08U
#define REJECTED_FLAG                0x10U
#define SEQUENCE_FLAG                0x20U
#define SPEED_FLAG                   0x40U
#define POWERED_FLAG                 0x80U
#define FAULT_CODE_MASK              0xFF00U

#define SETUP_QUERY                  0U
#define SETUP_INIT                   1U
#define SETUP_ARM                    2U
#define SETUP_CLEAR                  3U

#define SETUP_PENDING                1U
#define SETUP_BUSY                   2U
#define SETUP_OK                     3U
#define SETUP_REJECTED               4U

_Static_assert(CONTROL_PERIOD_MS == 2U, "FOC test requires a 2 ms TIM7 tick");
_Static_assert(FOC_TEST_CURRENT_MA > 0 && FOC_TEST_CURRENT_MA <= FOC_TEST_HIGH_CURRENT_MA,
               "Invalid calibration currents");
_Static_assert(FOC_TEST_HIGH_CURRENT_MA <= 6000, "Calibration bench ceiling is 6 A");
_Static_assert(FOC_TEST_DURATION_MS > 0U && FOC_TEST_DURATION_MS <= FOC_TEST_LONG_DURATION_MS &&
               FOC_TEST_LONG_DURATION_MS <= 3000U, "Bench pulse must be 1..3000 ms");
_Static_assert(MOTOR_RUN_ILIMIT_MA >= FOC_TEST_HIGH_CURRENT_MA && MOTOR_RUN_ILIMIT_MA <= 15000U,
               "Run limit must include the test current");
_Static_assert(FOC_TEST_BASELINE_MS >= FEEDBACK_TIMEOUT_MS && FOC_TEST_COAST_MS > 0U,
               "Baseline and coast must be bounded nonzero stages");
_Static_assert(FOC_TEST_BASELINE_MS + FOC_TEST_LONG_DURATION_MS + FOC_TEST_COAST_MS <= 6000U,
               "Calibration total must be <=6 seconds");
_Static_assert(FOC_TEST_SAMPLES >=
               (FOC_TEST_BASELINE_MS + FOC_TEST_LONG_DURATION_MS + FOC_TEST_COAST_MS) / CONTROL_PERIOD_MS + 16U,
               "Capture must cover the longest nominal 500 Hz run");
_Static_assert(FOC_TEST_START_RPM_X10 >= 0 && FOC_TEST_TRIP_RPM_X10 > FOC_TEST_START_RPM_X10,
               "Invalid bench speed limits");
_Static_assert(FOC_TEST_SLEW_MA_S == 0U ||
               (FOC_TEST_SLEW_MA_S >= 100U && FOC_TEST_SLEW_MA_S <= 250000U), "Invalid slew");

/* Numeric values are part of the can_first diagnostic output. */
typedef enum {
    TEST_IDLE, TEST_ACTIVE, TEST_STOPPING, TEST_DONE, TEST_FAILED,
    TEST_QUERY, TEST_INIT, TEST_ARM, TEST_CLEAR
} test_mode_t;

/* Requested outcome, separate from the current protocol handshake stage. */
typedef enum {
    OP_NONE, OP_INIT_ONLY, OP_PULSE, OP_CLEAR
} test_operation_t;

typedef struct {
    int32_t iq_ma, id_ma;
    uint16_t sequence, flags;
    uint32_t timestamp_ms, count;
    int32_t rpm_x10;
    uint16_t setup_sequence, ilimit_ma;
    uint8_t setup_operation, setup_result, init_phase;
} feedback_t;

static volatile feedback_t feedback;
static foc_feedback_assembler_t assembler;
static volatile test_mode_t mode;
static const char *volatile reason = "idle";
static volatile bool initialized, link_error, uart_error;
/* Main publishes requests under lock; only TIM7 advances the state machine
 * and submits CAN messages. RX publishes complete feedback under lock. */
static volatile test_operation_t requested_operation;
static volatile uint8_t stop_requested; /* 0 = none, 1 = STOP, 2 = ESTOP. */

/* Pulse execution and outstanding transmission. */
static uint32_t started_ms, last_tick_ms, progress_ms, seen_feedback;
static uint32_t tx_mask, tx_started_ms;
static uint16_t next_sequence, first_sequence, sent_count, ack_sequence;
static bool pulse_started, ack_seen, running_seen;

enum { STAGE_BASELINE, STAGE_DRIVE, STAGE_COAST, STAGE_UNKNOWN = 255 };
typedef struct {
    uint32_t ms, rx_count;
    int32_t rpm_x10;
    int16_t target_ma, iq_ma, id_ma;
    uint16_t sequence, flags;
    uint8_t stage, reserved;
} calibration_sample_t;
_Static_assert(sizeof(calibration_sample_t) == 24U, "Recheck calibration RAM budget");
static calibration_sample_t capture[FOC_TEST_SAMPLES];
static volatile uint32_t capture_count;
static volatile bool capture_active, export_pending;
static const char *volatile capture_trip;
static volatile uint8_t selected_profile, run_profile;
static int16_t run_current_ma;
static uint32_t run_duration_ms;
/* Offsets in this run's sequence range, set only after successful enqueue.
 * A late feedback is labelled with its accepted command, not today's stage. */
static uint16_t stage_offset[3];
static uint32_t export_index;
static uint8_t export_header;
static const char *volatile capture_reason;
static volatile bool capture_stop_ok, capture_finished;

static int16_t profile_current(uint8_t profile)
{
    int16_t ma = profile % 3U == 0U ? FOC_TEST_CURRENT_MA : FOC_TEST_HIGH_CURRENT_MA;
    return profile < 3U ? ma : (int16_t)-ma;
}

static uint32_t profile_duration(uint8_t profile)
{
    return profile % 3U == 2U ? FOC_TEST_LONG_DURATION_MS : FOC_TEST_DURATION_MS;
}

static bool near_stopped(const feedback_t *f)
{
    return (f->flags & SPEED_FLAG) && f->rpm_x10 >= -FOC_TEST_START_RPM_X10 &&
           f->rpm_x10 <= FOC_TEST_START_RPM_X10;
}

/* Called with IRQs masked from the complete-feedback publisher. No UART or
 * fitting here. Latch violations so a later valid sample cannot hide one. */
static void capture_feedback(const feedback_t *f)
{
    if (!capture_active || !pulse_started) return;
    uint16_t offset = (uint16_t)(f->sequence - first_sequence);
    uint8_t stage = STAGE_UNKNOWN;
    if ((f->flags & SEQUENCE_FLAG) && offset < sent_count) {
        stage = offset >= stage_offset[STAGE_COAST] ? STAGE_COAST :
                offset >= stage_offset[STAGE_DRIVE] ? STAGE_DRIVE : STAGE_BASELINE;
    }
    if (capture_count < FOC_TEST_SAMPLES) {
        capture[capture_count++] = (calibration_sample_t){
            .ms = f->timestamp_ms - started_ms, .rx_count = f->count,
            .rpm_x10 = f->rpm_x10, .target_ma = stage == STAGE_DRIVE ? run_current_ma : 0,
            .iq_ma = (int16_t)f->iq_ma, .id_ma = (int16_t)f->id_ma,
            .sequence = f->sequence, .flags = f->flags, .stage = stage
        };
    } else if (!capture_trip) capture_trip = "capture_full";
    if (capture_trip) return;
    if ((f->flags & (FAULT_FLAG | REJECTED_FLAG | FAULT_CODE_MASK)) ||
        (f->flags & (SESSION_FLAG | ALIGNED_FLAG)) != (SESSION_FLAG | ALIGNED_FLAG))
        capture_trip = "foc_rejected_or_fault";
    else if (running_seen && (f->flags & (RUN_FLAG | POWERED_FLAG)) != (RUN_FLAG | POWERED_FLAG))
        capture_trip = "foc_output_lost";
    else if (!(f->flags & SPEED_FLAG)) capture_trip = "speed_invalid";
    else if (f->rpm_x10 >= FOC_TEST_TRIP_RPM_X10 || f->rpm_x10 <= -FOC_TEST_TRIP_RPM_X10)
        capture_trip = "overspeed";
    else if (stage == STAGE_BASELINE && !near_stopped(f)) capture_trip = "baseline_moving";
}

/* STOP requires both a bus ACK and a new output-off feedback sample. */
static uint32_t stop_started_ms;
static bool stop_inflight, abort_requested, emergency_stop;
static volatile bool stop_transmitted;
static volatile bool stop_confirmed;
static uint32_t stop_feedback_count, stop_acked_ms;

/* QUERY -> INIT/ARM/CLEAR handshake, with one operation per request. */
static test_operation_t setup_goal;
static bool setup_sent;
static uint16_t setup_sequence;
static uint32_t setup_started_ms, setup_tx_ms, setup_feedback_count;
static bool arm_rx_glitch_seen;

/* Main-loop UART output and IRQ diagnostics. */
static bool prompt_pending, status_pending, selection_pending;
static uint32_t print_ms, uart_errors_seen, uart_dropped_seen;
/* Frozen before STOP/ESTOP changes the peer state or bus error registers. */
typedef struct {
    uint32_t tick_ms, state, flags, hal_error, psr, ecr;
    bool wait_arm;
} can_error_diag_t;
static volatile can_error_diag_t first_can_error;
static volatile bool can_diag_pending;
static volatile uint32_t can_diag_generation;

static bool setup_active(void)
{
    return mode == TEST_QUERY || mode == TEST_INIT || mode == TEST_ARM || mode == TEST_CLEAR;
}

static bool busy(void)
{
    return mode == TEST_ACTIVE || mode == TEST_STOPPING || setup_active() || export_pending;
}

static uint8_t setup_opcode(void)
{
    switch (mode) {
    case TEST_INIT: return SETUP_INIT;
    case TEST_ARM: return SETUP_ARM;
    case TEST_CLEAR: return SETUP_CLEAR;
    default: return SETUP_QUERY;
    }
}

static uint32_t lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t signed16(const uint8_t *p)
{
    uint16_t v = get16(p);
    return v < 0x8000U ? (int32_t)v : (int32_t)v - 65536;
}

static bool transmit(uint32_t id, const uint8_t *data, bool has_payload, uint32_t now)
{
    FDCAN_TxHeaderTypeDef h = {0};
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) return false;
    h.Identifier = id;
    h.IdType = FDCAN_EXTENDED_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = has_payload ? FDCAN_DLC_BYTES_8 : FDCAN_DLC_BYTES_0;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data) != HAL_OK) return false;
    tx_mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    tx_started_ms = now;
    return true;
}

static void begin_stop(uint32_t now, bool emergency, const char *why)
{
    capture_active = false;
    mode = TEST_STOPPING;
    reason = why;
    emergency_stop = emergency;
    stop_started_ms = now;
    stop_inflight = abort_requested = false;
    stop_transmitted = false;
    stop_confirmed = false;
    requested_operation = setup_goal = OP_NONE;
}

static void begin_setup(test_mode_t next, uint32_t now)
{
    mode = next;
    setup_started_ms = now;
    setup_feedback_count = feedback.count;
    setup_sent = false;
    if (next == TEST_ARM) arm_rx_glitch_seen = false;
    reason = next == TEST_QUERY ? "query" : next == TEST_INIT ? "init" :
             next == TEST_ARM ? "arm" : "clear";
}

static void begin_pulse(uint32_t now)
{
    mode = TEST_ACTIVE;
    reason = "starting";
    pulse_started = ack_seen = running_seen = stop_transmitted = false;
    stop_confirmed = false;
    sent_count = 0U;
    first_sequence = next_sequence;
    seen_feedback = feedback.count;
    started_ms = progress_ms = last_tick_ms = now;
    run_profile = selected_profile;
    run_current_ma = profile_current(run_profile);
    run_duration_ms = profile_duration(run_profile);
    stage_offset[STAGE_BASELINE] = 0U;
    stage_offset[STAGE_DRIVE] = stage_offset[STAGE_COAST] = UINT16_MAX;
    capture_count = export_index = export_header = 0U;
    capture_trip = NULL;
    capture_finished = false;
    export_pending = capture_active = true;
}

static void handle_query_feedback(const feedback_t *f, uint32_t now)
{
    setup_sequence = (uint16_t)(f->setup_sequence + 1U);
    next_sequence = (uint16_t)(f->sequence + 1U);
    if (setup_goal == OP_CLEAR) {
        begin_setup(TEST_CLEAR, now);
    } else if (f->flags & (FAULT_FLAG | FAULT_CODE_MASK)) {
        mode = TEST_FAILED;
        reason = "foc_fault_clear_required";
    } else if ((f->flags & (SESSION_FLAG | RUN_FLAG | POWERED_FLAG)) || f->init_phase ||
               f->setup_result == SETUP_PENDING || f->setup_result == SETUP_BUSY) {
        mode = TEST_FAILED;
        reason = "foc_busy_send_stop";
    } else {
        bool can_arm = setup_goal == OP_PULSE && (f->flags & ALIGNED_FLAG);
        begin_setup(can_arm ? TEST_ARM : TEST_INIT, now);
    }
}

static void handle_setup_feedback(const feedback_t *f, uint32_t now)
{
    if (f->setup_operation != setup_opcode() || f->setup_sequence != setup_sequence) return;
    if (f->setup_result >= SETUP_REJECTED) {
        begin_stop(now, true, "setup_rejected_or_failed");
        return;
    }
    if (f->setup_result != SETUP_OK) return;

    bool valid = !(f->flags & (FAULT_FLAG | FAULT_CODE_MASK | RUN_FLAG | POWERED_FLAG)) &&
                 f->init_phase == 0U;
    if (mode == TEST_CLEAR) {
        valid = valid && !(f->flags & SESSION_FLAG);
    } else {
        valid = valid && (f->flags & ALIGNED_FLAG) && f->ilimit_ma == MOTOR_RUN_ILIMIT_MA &&
                ((mode == TEST_ARM) == ((f->flags & SESSION_FLAG) != 0U));
    }
    if (!valid) {
        begin_stop(now, true, "setup_status_invalid");
    } else if (mode == TEST_CLEAR) {
        mode = TEST_IDLE;
        reason = "clear_ok";
    } else if (mode == TEST_INIT) {
        if (setup_goal == OP_INIT_ONLY) {
            mode = TEST_IDLE;
            reason = "init_ok";
        } else {
            ++setup_sequence;
            begin_setup(TEST_ARM, now);
        }
    } else {
        if (!near_stopped(f)) begin_stop(now, false, "start_speed_invalid_or_moving");
        else begin_pulse(now);
    }
}

static void service_setup(uint32_t now)
{
    feedback_t f = feedback;
    if (setup_sent && f.count != setup_feedback_count) {
        setup_feedback_count = f.count;
        if (mode == TEST_QUERY) handle_query_feedback(&f, now);
        else handle_setup_feedback(&f, now);
    }
    if (!setup_active()) return;
    uint32_t timeout = mode == TEST_INIT ? INIT_TIMEOUT_MS : SETUP_TIMEOUT_MS;
    if ((uint32_t)(now - setup_started_ms) >= timeout) {
        if (mode == TEST_QUERY) { mode = TEST_FAILED; reason = "query_timeout"; }
        else begin_stop(now, true, "setup_timeout");
        return;
    }
    if (mode != TEST_QUERY && (uint32_t)(now - f.timestamp_ms) >= SETUP_HEARTBEAT_TIMEOUT_MS) {
        begin_stop(now, true, "setup_feedback_timeout");
        return;
    }
    /* INIT/ARM/CLEAR are sent once. Continuous feedback reports their result;
     * only read-only QUERY is retried. Never restart a calibration on timeout. */
    if (!setup_sent || (mode == TEST_QUERY && (uint32_t)(now - setup_tx_ms) >= QUERY_RETRY_MS)) {
        uint8_t op = setup_opcode();
        uint16_t seq = op == SETUP_QUERY ? 0U : setup_sequence;
        uint32_t limit = op == SETUP_INIT || op == SETUP_ARM ? MOTOR_RUN_ILIMIT_MA : 0U;
        uint8_t data[8] = {op, 2U, (uint8_t)seq, (uint8_t)(seq >> 8),
            (uint8_t)limit, (uint8_t)(limit >> 8), (uint8_t)(limit >> 16), (uint8_t)(limit >> 24)};
        if (!transmit(SETUP_ID, data, true, now)) begin_stop(now, true, "tx_full");
        else { setup_sent = true; setup_tx_ms = now; }
    }
}

static void service_stop(uint32_t now)
{
    if (stop_transmitted) {
        feedback_t f = feedback;
        if (f.count != stop_feedback_count &&
            (uint32_t)(now - f.timestamp_ms) < STOP_FEEDBACK_TIMEOUT_MS &&
            !(f.flags & (SESSION_FLAG | RUN_FLAG | POWERED_FLAG)) && f.init_phase == 0U) {
            stop_confirmed = true;
            mode = emergency_stop ? TEST_FAILED : TEST_DONE;
        } else if ((uint32_t)(now - stop_acked_ms) >= STOP_FEEDBACK_TIMEOUT_MS) {
            mode = TEST_FAILED;
            reason = "stop_feedback_timeout";
        }
        return;
    }
    /* Cancel an outstanding current command before submitting STOP. Do not
     * block waiting for cancellation, or let FIFO order replay old current. */
    if (tx_mask && HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, tx_mask)) {
        if (!stop_inflight && !abort_requested) {
            abort_requested = HAL_FDCAN_AbortTxRequest(&hfdcan1, tx_mask) == HAL_OK;
        }
    } else {
        if (stop_inflight && (hfdcan1.Instance->TXBTO & tx_mask)) {
            stop_transmitted = true; /* Bus ACK, not proof of stopped mechanics. */
            stop_acked_ms = now;
            tx_mask = 0U;
            return;
        }
        tx_mask = 0U;
        stop_inflight = false;
        if ((uint32_t)(now - stop_started_ms) < STOP_TIMEOUT_MS) {
            const uint8_t empty[8] = {0};
            stop_inflight = transmit(emergency_stop ? ESTOP_ID : STOP_ID, empty, false, now);
            if (stop_inflight) stop_feedback_count = feedback.count;
        }
    }
    if ((uint32_t)(now - stop_started_ms) >= STOP_TIMEOUT_MS) {
        if (tx_mask) (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, tx_mask);
        mode = TEST_FAILED;
        reason = "stop_unconfirmed";
        /* No more target frames. FOC's independent 100 ms watchdog remains. */
    }
}

bool app_foc_test_init(void)
{
    FDCAN_FilterTypeDef filter = {0};
    first_can_error = (can_error_diag_t){0};
    can_diag_pending = false;
    can_diag_generation = 0U;
    selected_profile = 0U;
    capture_count = export_index = export_header = 0U;
    capture_active = export_pending = capture_finished = false;
    capture_trip = NULL;
    /* MX_FDCAN1_Init() owns all peripheral configuration and HAL init.
     * Here we only install protocol filters/notifications and start CAN. */
    memset(&assembler, 0, sizeof(assembler));
    filter.IdType = FDCAN_EXTENDED_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = FEEDBACK_ID;
    filter.FilterID2 = FEEDBACK_ID + 2U;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan1,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
            FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR |
            FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RAM_ACCESS_FAILURE, 0U) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return false;
    /* Prepare once at boot, asynchronously in TIM7. INIT also applies our
     * run limit when the peer can reuse an existing calibration. Never ARM
     * until a separate user request arrives after preparation has finished. */
    setup_goal = OP_INIT_ONLY;
    begin_setup(TEST_QUERY, HAL_GetTick());
    initialized = true;
    prompt_pending = selection_pending = true;
    return true;
}

void app_foc_test_rx(uint32_t flags)
{
    if (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) app_foc_test_error(flags);
    /* G4 FIFO depth is three; bound work even under continuous bus traffic. */
    for (unsigned i = 0U; i < 3U && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0); ++i) {
        FDCAN_RxHeaderTypeDef h;
        uint8_t frame[64], data[20];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, frame) != HAL_OK) {
            app_foc_test_error(0U);
            break;
        }
        if (h.Identifier < FEEDBACK_ID || h.Identifier > FEEDBACK_ID + 2U ||
            h.IdType != FDCAN_EXTENDED_ID || h.RxFrameType != FDCAN_DATA_FRAME ||
            h.FDFormat != FDCAN_CLASSIC_CAN || h.BitRateSwitch != FDCAN_BRS_OFF ||
            h.DataLength != FDCAN_DLC_BYTES_8) continue;
        if (!foc_feedback_push(&assembler, (uint8_t)(h.Identifier - FEEDBACK_ID),
                               frame, HAL_GetTick(), data)) continue;
        uint32_t rpm = (uint32_t)data[8] | ((uint32_t)data[9] << 8) |
                       ((uint32_t)data[10] << 16) | ((uint32_t)data[11] << 24);
        feedback_t f = {
            .iq_ma = signed16(data), .id_ma = signed16(data + 2),
            .sequence = get16(data + 4), .flags = get16(data + 6),
            .timestamp_ms = HAL_GetTick(),
            .rpm_x10 = rpm <= INT32_MAX ? (int32_t)rpm : -1 - (int32_t)(UINT32_MAX - rpm),
            .setup_sequence = get16(data + 14), .ilimit_ma = get16(data + 18),
            .setup_operation = data[12], .setup_result = data[13], .init_phase = data[16]
        };
        uint32_t mask = lock();
        f.count = feedback.count + 1U;
        feedback = f; /* TIM7 cannot observe a partially published frame. */
        capture_feedback(&f);
        __set_PRIMASK(mask);
    }
}

void app_foc_test_error(uint32_t flags)
{
    uint32_t mask = lock();
    if (!link_error) {
        can_error_diag_t d = {
            .tick_ms = HAL_GetTick(), .state = (uint32_t)mode, .flags = flags,
            .hal_error = hfdcan1.ErrorCode,
            .psr = hfdcan1.Instance->PSR, .ecr = hfdcan1.Instance->ECR
        };
        /* v22d resets its CAN peripheral during ARM. Allow one isolated RX
         * stuff error immediately after that request, while output is still
         * prohibited. Require a new complete, matching ARM OK afterwards.
         * Repeated errors, TX errors and faults in every other stage remain
         * fatal. Never retry ARM or extend the setup/heartbeat deadlines. */
        d.wait_arm = mode == TEST_ARM && setup_sent && !arm_rx_glitch_seen &&
            (uint32_t)(d.tick_ms - setup_tx_ms) <= ARM_CAN_RESET_WINDOW_MS &&
            flags == 0U && d.hal_error == HAL_FDCAN_ERROR_PROTOCOL_ARBT &&
            (d.psr & 7U) == 1U && !(d.psr & (FDCAN_PSR_EP | FDCAN_PSR_BO)) &&
            (d.ecr & 0xFFU) == 0U && ((d.ecr >> 8) & 0x7FU) <= 1U;
        first_can_error = d;
        ++can_diag_generation;
        can_diag_pending = true;
        if (d.wait_arm) {
            arm_rx_glitch_seen = true;
            /* HAL retains ErrorCode and would repeat the callback on later
             * healthy RX interrupts unless this handled bit is consumed. */
            hfdcan1.ErrorCode &= ~HAL_FDCAN_ERROR_PROTOCOL_ARBT;
            memset(&assembler, 0, sizeof(assembler));
            setup_feedback_count = feedback.count;
            __set_PRIMASK(mask);
            return;
        }
    }
    link_error = true;
    __set_PRIMASK(mask);
}
void app_foc_test_uart_error(void) { uart_error = true; }

static void service_pulse(uint32_t now)
{
    if (mode == TEST_ACTIVE) {
        if (link_error || uart_error) {
            begin_stop(now, true, link_error ? "can_error" : "uart_error");
        } else if ((uint32_t)(now - last_tick_ms) > TICK_MAX_GAP_MS) {
            begin_stop(now, true, "tick_late");
        }
        last_tick_ms = now;
    }
    if (mode == TEST_ACTIVE && feedback.count != seen_feedback) {
        /* TIM7 outranks FDCAN; the publisher uses a short critical section. */
        feedback_t f = feedback;
        seen_feedback = f.count;
        if ((f.flags & (FAULT_FLAG | REJECTED_FLAG | FAULT_CODE_MASK)) ||
            !(f.flags & SESSION_FLAG) || !(f.flags & ALIGNED_FLAG)) {
            begin_stop(now, true, "foc_rejected_or_fault");
        } else {
            /* Only acknowledge this pulse's submitted sequence range. */
            bool ours = (f.flags & SEQUENCE_FLAG) && sent_count &&
                        (uint16_t)(f.sequence - first_sequence) < sent_count;
            uint16_t delta = (uint16_t)(f.sequence - ack_sequence);
            if (ours && (!ack_seen || (delta && delta < 0x8000U))) {
                ack_seen = true;
                ack_sequence = f.sequence;
                progress_ms = now;
            }
            bool running = (f.flags & (RUN_FLAG | POWERED_FLAG)) == (RUN_FLAG | POWERED_FLAG);
            if (running && ours) { running_seen = true; reason = "running"; }
            else if (running_seen) begin_stop(now, true, "foc_output_lost");
        }
    }
    if (mode == TEST_ACTIVE && pulse_started &&
        (((uint32_t)(now - progress_ms) >= FEEDBACK_TIMEOUT_MS) ||
         (!running_seen && (uint32_t)(now - started_ms) >= FEEDBACK_TIMEOUT_MS))) {
        begin_stop(now, true, "feedback_or_ack_timeout");
    }
    if (mode == TEST_ACTIVE && pulse_started &&
        (uint32_t)(now - started_ms) >= FOC_TEST_BASELINE_MS + run_duration_ms + FOC_TEST_COAST_MS) {
        bool executed = ack_seen && running_seen;
        begin_stop(now, !executed, executed ? "completed" : "execution_unconfirmed");
    }
    if (mode == TEST_ACTIVE) {
        uint32_t elapsed = (uint32_t)(now - started_ms);
        uint8_t stage = elapsed < FOC_TEST_BASELINE_MS ? STAGE_BASELINE :
                        elapsed < FOC_TEST_BASELINE_MS + run_duration_ms ? STAGE_DRIVE : STAGE_COAST;
        uint16_t current = stage == STAGE_DRIVE ? (uint16_t)run_current_ma : 0U;
        uint8_t data[8] = {(uint8_t)current, (uint8_t)(current >> 8),
                          (uint8_t)FOC_TEST_SLEW_MA_S, (uint8_t)(FOC_TEST_SLEW_MA_S >> 8),
                          (uint8_t)(FOC_TEST_SLEW_MA_S >> 16), (uint8_t)(FOC_TEST_SLEW_MA_S >> 24),
                          (uint8_t)next_sequence, (uint8_t)(next_sequence >> 8)};
        if (!transmit(COMMAND_ID, data, true, now)) begin_stop(now, true, "tx_full");
        else {
            if (stage_offset[stage] == UINT16_MAX) stage_offset[stage] = sent_count;
            ++next_sequence;
            ++sent_count;
            if (!pulse_started) {
                pulse_started = true;
                started_ms = progress_ms = now;
            }
        }
    }
}

void app_foc_test_tick(void)
{
    if (!initialized) return;
    uint32_t now = HAL_GetTick();
    if (stop_requested) {
        uint8_t request = stop_requested;
        stop_requested = 0U;
        begin_stop(now, request == 2U, request == 2U ? "manual_estop" : "manual_stop");
    }
    if (mode == TEST_ACTIVE && capture_trip) begin_stop(now, true, capture_trip);
    if (requested_operation != OP_NONE && !busy()) {
        test_operation_t operation = requested_operation;
        requested_operation = OP_NONE;
        if (link_error || uart_error || tx_mask) {
            reason = "reset_required";
        } else {
            setup_goal = operation;
            sent_count = 0U;
            stop_transmitted = stop_confirmed = false;
            begin_setup(TEST_QUERY, now);
        }
    }
    if (mode == TEST_ACTIVE || setup_active()) {
        if (link_error || uart_error) {
            begin_stop(now, true, link_error ? "can_error" : "uart_error");
        } else if (tx_mask) {
            if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, tx_mask)) {
                if ((uint32_t)(now - tx_started_ms) >= TX_TIMEOUT_MS) begin_stop(now, true, "tx_stalled");
                else return;
            } else if (!(hfdcan1.Instance->TXBTO & tx_mask)) {
                begin_stop(now, true, "tx_failed");
            } else tx_mask = 0U;
        }
    }
    if (setup_active()) service_setup(now);
    if (mode == TEST_ACTIVE) service_pulse(now);
    if (mode == TEST_STOPPING) service_stop(now);
    if (export_pending && !capture_finished && (mode == TEST_DONE || mode == TEST_FAILED)) {
        capture_reason = reason;
        capture_stop_ok = stop_confirmed;
        capture_finished = true;
    }
}

static void receive_commands(void)
{
    uint8_t commands[DRIVER_UART_RX_CAPACITY];
    uint16_t n = driver_uart_read(commands, sizeof(commands));
    bool go = false, prepare_only = false, clear = false, stop = false, emergency = false, dump = false;
    uint8_t selection = 0U;
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (uart.uart_errors != uart_errors_seen || uart.rx_dropped_bytes != uart_dropped_seen ||
        !uart.rx_running) {
        uart_error = true;
        uart_errors_seen = uart.uart_errors;
        uart_dropped_seen = uart.rx_dropped_bytes;
    }
    for (uint16_t i = 0U; i < n; ++i) {
        if (commands[i] == 'g') go = true;
        if (commands[i] == 'i') prepare_only = true;
        if (commands[i] == 'c') clear = true;
        if (commands[i] == 's') stop = true;
        if (commands[i] == '!') emergency = true;
        if (commands[i] == '?') status_pending = selection_pending = true;
        if (commands[i] >= '1' && commands[i] <= '6') selection = commands[i] - '0';
        if (commands[i] == 'd') dump = true;
    }
    uint32_t mask = lock();
    if (stop || emergency) {
        stop_requested = emergency ? 2U : 1U;
        requested_operation = OP_NONE;
        status_pending = true;
    } else if (go || clear || prepare_only || selection || dump) {
        if (dump && !go && !clear && !prepare_only && !selection && !busy() &&
            !stop_requested && requested_operation == OP_NONE && capture_finished) {
            /* Reading the frozen record remains possible after a latched
             * CAN/UART error; it cannot arm or clear the motor. */
            export_index = export_header = 0U;
            export_pending = true;
        } else if (!busy() && !stop_requested && !link_error && !uart_error && !tx_mask &&
            requested_operation == OP_NONE) {
            /* One pending operation; CLEAR then init-only win over a run
             * request in the same input batch. Busy requests are not queued. */
            if (clear || prepare_only) requested_operation = clear ? OP_CLEAR : OP_INIT_ONLY;
            else if (selection) {
                selected_profile = selection - 1U;
                selection_pending = true;
                /* A batch containing selection cannot also start output. */
            } else if (go && !dump) requested_operation = OP_PULSE;
        }
        status_pending = true; /* Repeated g never extends an active pulse. */
    }
    __set_PRIMASK(mask);
}

/* Main loop only, immutable buffer after the timer finalizes STOP. Advance
 * only when DMA accepts a line; no formatting in the control/RX interrupts. */
static void export_capture(void)
{
    if (!capture_finished || capture_active || mode == TEST_STOPPING || setup_active()) return;
    if (export_header == 0U) {
        if (driver_uart_printf("# foc_cal_v1 samples=%lu profile=%u current_ma=%d drive_ms=%lu baseline_ms=%lu coast_ms=%lu slew_ma_s=%lu\r\n",
            (unsigned long)capture_count, (unsigned)run_profile + 1U, (int)run_current_ma,
            (unsigned long)run_duration_ms, (unsigned long)FOC_TEST_BASELINE_MS,
            (unsigned long)FOC_TEST_COAST_MS, (unsigned long)FOC_TEST_SLEW_MA_S)) ++export_header;
    } else if (export_header == 1U) {
        if (driver_uart_printf("# result reason=%s stop_ok=%u limit_ma=%u trip_rpm_x10=%ld time=host_complete_rx_ms\r\n",
            capture_reason, capture_stop_ok ? 1U : 0U, (unsigned)MOTOR_RUN_ILIMIT_MA,
            (long)FOC_TEST_TRIP_RPM_X10)) ++export_header;
    } else if (export_header == 2U) {
        if (driver_uart_printf("ms,rx_count,stage,target_ma,iq_ma,id_ma,rpm_x10,sequence,flags\r\n")) ++export_header;
    } else if (export_index < capture_count) {
        const calibration_sample_t *s = &capture[export_index];
        if (driver_uart_printf("%lu,%lu,%u,%d,%d,%d,%ld,%u,%u\r\n",
            (unsigned long)s->ms, (unsigned long)s->rx_count, (unsigned)s->stage,
            (int)s->target_ma, (int)s->iq_ma, (int)s->id_ma, (long)s->rpm_x10,
            (unsigned)s->sequence, (unsigned)s->flags)) ++export_index;
    } else if (driver_uart_printf("# foc_cal_end samples=%lu\r\n", (unsigned long)capture_count)) {
        export_pending = false;
        status_pending = true;
    }
}

static void print_selection(void)
{
    if (driver_uart_printf("FOC profile=%u current_ma=%d drive_ms=%lu baseline_ms=%lu coast_ms=%lu limit_ma=%u slew_ma_s=%lu start_rpm_x10=%ld trip_rpm_x10=%ld\r\n",
        (unsigned)selected_profile + 1U, (int)profile_current(selected_profile),
        (unsigned long)profile_duration(selected_profile), (unsigned long)FOC_TEST_BASELINE_MS,
        (unsigned long)FOC_TEST_COAST_MS, (unsigned)MOTOR_RUN_ILIMIT_MA,
        (unsigned long)FOC_TEST_SLEW_MA_S, (long)FOC_TEST_START_RPM_X10, (long)FOC_TEST_TRIP_RPM_X10))
        selection_pending = false;
}

static void print_can_diagnostic(void)
{
    uint32_t mask = lock();
    can_error_diag_t d = first_can_error;
    uint32_t generation = can_diag_generation;
    __set_PRIMASK(mask);
    if (driver_uart_printf("FOC can_first ms=%lu state=%lu irq=0x%08lX hal=0x%08lX psr=0x%08lX ecr=0x%08lX lec=%lu dlec=%lu tec=%lu rec=%lu ep=%lu bo=%lu action=%s\r\n",
        (unsigned long)d.tick_ms, (unsigned long)d.state, (unsigned long)d.flags,
        (unsigned long)d.hal_error, (unsigned long)d.psr, (unsigned long)d.ecr,
        (unsigned long)(d.psr & 7U), (unsigned long)((d.psr >> 8) & 7U),
        (unsigned long)(d.ecr & 0xFFU), (unsigned long)((d.ecr >> 8) & 0x7FU),
        (unsigned long)((d.psr >> 5) & 1U), (unsigned long)((d.psr >> 7) & 1U),
        d.wait_arm ? "wait_arm" : "estop")) {
        mask = lock();
        if (generation == can_diag_generation) can_diag_pending = false;
        __set_PRIMASK(mask);
    }
}

static void print_status(void)
{
    uint32_t now = HAL_GetTick();
    if (!status_pending && (uint32_t)(now - print_ms) < STATUS_PERIOD_MS) return;
    uint32_t mask = lock();
    feedback_t f = feedback;
    test_mode_t m = mode;
    const char *why = reason;
    uint16_t sent = sent_count;
    bool stopped = stop_transmitted;
    bool confirmed = stop_confirmed;
    __set_PRIMASK(mask);
    static const char *const names[] = {"idle", "active", "stopping", "done", "failed",
                                      "query", "init", "arm", "clear"};
    if (driver_uart_printf("FOC state=%s reason=%s sent=%u iq=%ld id=%ld seq=%u flags=%04X age=%lu stop_tx=%u stop_ok=%u rx=%lu setup=%u/%u/%u phase=%u limit=%u rpm_x10=%ld fault=%u\r\n",
        names[m], why, (unsigned)sent, (long)f.iq_ma, (long)f.id_ma, (unsigned)f.sequence,
        (unsigned)f.flags, (unsigned long)(f.count ? now - f.timestamp_ms : UINT32_MAX), stopped ? 1U : 0U,
        confirmed ? 1U : 0U,
        (unsigned long)f.count, (unsigned)f.setup_operation, (unsigned)f.setup_result,
        (unsigned)f.setup_sequence, (unsigned)f.init_phase, (unsigned)f.ilimit_ma, (long)f.rpm_x10,
        (unsigned)(f.flags >> 8))) {
        print_ms = now;
        status_pending = false;
    }
}

void app_foc_test_process(void)
{
    receive_commands();

    if (prompt_pending) {
        if (driver_uart_printf("FOC calibration CAN 1M EXT v2: boot=auto-init; 1..6=select, g=run, i=init, c=CLEAR, s=STOP, !=ESTOP, ?=status, d=CSV again. Selection does not run. INIT may use 8 A.\r\n")) {
            prompt_pending = false;
        }
        return;
    }
    if (can_diag_pending) print_can_diagnostic();
    else if (export_pending && capture_finished) export_capture();
    else if (selection_pending) print_selection();
    else print_status();
}
#endif
