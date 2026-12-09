#include "app_debug.h"
#include "app_balance.h"
#include "app_config.h"
#include "app_storage.h"
#include "app_capture.h"
#include "app_identify.h"
#include "app_control.h"
#include "app_fault.h"
#include "config.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_uart.h"
#ifdef REAR_UART
#include "rear_serial.h"
#endif
#include "main.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>

/* All formatting and UART ownership is in the main loop. IRQ writers only
 * copy bounded records under a short PRIMASK critical section. */
#define COMMAND_SIZE 128U
#define REPLY_COUNT 8U
#define REPLY_SIZE 256U
#define EVENT_COUNT 64U
#define INPUT_TIMEOUT_MS 2000U
#define REPORT_ROWS 7U
#define FAULT_META_ROWS 5U

typedef enum { JOB_NONE, JOB_CONFIG, JOB_FIELDS, JOB_DIFF, JOB_HELP, JOB_STATUS, JOB_DETAIL, JOB_FAULT, JOB_CHECK, JOB_LOG, JOB_CAPTURE, JOB_STREAM, JOB_REAR_TRACE } job_t;
typedef enum { LOG_INFO, LOG_WARN, LOG_ERROR } level_t;
typedef enum { EV_BOOT, EV_MODE, EV_FAULT, EV_MOTOR_STOP,
    EV_REQUEST, EV_UART, EV_CAPTURE, EV_INPUT, EV_TX_ABORT } event_kind_t;

typedef struct {
    uint32_t sequence, ms, a, b;
    event_kind_t kind;
    level_t level;
} event_t;
typedef struct {
    uint32_t ms, mode, faults, flags, motor_age;
    float roll, rate, wheel_rpm, torque, roll_ref;
    driver_motor_protocol_feedback_t foc;
    driver_motor_diag_t can;
    uint32_t imu_age_ms;
    bool prepared, stopped, requested;
    driver_uart_stats_t uart;
    app_capture_perf_t perf;
    uint32_t log_count, log_overwritten;
} report_t;
typedef struct {
    bool valid;
    uint32_t source, cause;
    report_t report;
    app_balance_tuning_t tuning;
} fault_record_t;

/* IRQ writers and main-loop history readers use bounded locked copies. */
static struct {
    event_t entries[EVENT_COUNT];
    uint32_t next, count, overwritten, follow_cursor;
    bool following;
    level_t level;
} history;
static fault_record_t first_fault;
static bool initialized;

/* Main-loop-owned parser and ordinary replies. No executable command queue. */
static struct {
    char input[COMMAND_SIZE], replies[REPLY_COUNT][REPLY_SIZE];
    uint16_t length;
    bool discard, tx_resync;
    uint32_t head, tail, lost, input_ms, recovery_ms;
    uint32_t rejected, rejection_ms;
    driver_uart_stats_t previous_uart;
} console;

/* One bulk output at a time; formatters never change this cursor. */
static struct {
    job_t kind;
    uint32_t id, row, log_cursor, log_end;
    unsigned stage;
    char line[DRIVER_UART_TX_CAPACITY];
    report_t report;
    fault_record_t fault;
    app_control_start_check_t check;
    app_balance_tuning_t config, compare;
    uint32_t config_revision;
} output;

/* Main-loop wire state. A frozen text fragment completes before another
 * message is scheduled. End-of-stream owns UART until its DMA completes. */
static struct {
    bool pending, active, began, ending, finishing;
    bool moving_meta, last_aux, aux_end;
    uint32_t sequence;
    uint16_t text_length, text_offset;
    uint8_t text_type, end[48];
    char text[DRIVER_UART_TX_CAPACITY];
} binary;

static bool binary_send(uint8_t type, const uint8_t *payload, uint16_t length)
{
    uint8_t frame[APP_CAPTURE_DYNAMIC_FRAME_SIZE];
    app_capture_binary_frame(frame, type, binary.sequence, payload, length);
    if (!driver_uart_write(frame, app_capture_binary_frame_bytes())) return false;
    ++binary.sequence;
    return true;
}

static void binary_text(uint8_t type, const char *text, size_t length)
{
    if (!length || length >= sizeof(binary.text)) return;
    memcpy(binary.text, text, length);
    binary.text_type = type;
    binary.text_length = (uint16_t)length;
    binary.text_offset = 0U;
}

static void binary_text_send(void)
{
    uint16_t left = binary.text_length - binary.text_offset;
    uint16_t size = left > APP_CAPTURE_BINARY_PAYLOAD_SIZE ? APP_CAPTURE_BINARY_PAYLOAD_SIZE : left;
    uint8_t type = binary.text_type;
    if (binary.text_offset == 0U) type |= APP_CAPTURE_BINARY_FIRST;
    if (size == left) type |= APP_CAPTURE_BINARY_LAST;
    if (binary_send(type, (const uint8_t *)binary.text + binary.text_offset, size)) {
        binary.text_offset += size;
        if (binary.text_offset == binary.text_length) binary.text_length = 0U;
    }
}

/* Events and first-fault snapshot: bounded writes, no UART dependency. */
static void event_push(event_kind_t kind, level_t level, uint32_t a, uint32_t b)
{
    if (!initialized) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    history.entries[history.next % EVENT_COUNT] = (event_t){history.next, HAL_GetTick(), a, b, kind, level};
    ++history.next;
    if (history.count < EVENT_COUNT) ++history.count;
    else ++history.overwritten;
    __set_PRIMASK(mask);
}

static void take_report(report_t *r)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    r->ms = HAL_GetTick();
    r->mode = (uint32_t)app_control_mode; r->faults = app_fault_flags;
    driver_imu_data_t imu = driver_imu_data;
    driver_motor_feedback_t motor = driver_motor_feedback[0];
    r->imu_age_ms = imu.valid ? (uint32_t)(r->ms - imu.timestamp_ms) : UINT32_MAX;
    r->motor_age = motor.valid ? (uint32_t)(r->ms - motor.timestamp_ms) : UINT32_MAX;
    r->flags = (imu.valid ? 1U : 0U) | (motor.valid ? 2U : 0U) |
        ((imu.valid && r->imu_age_ms <= IMU_TIMEOUT_MS) ? 4U : 0U) |
        ((motor.valid && r->motor_age <= MOTOR_TIMEOUT_MS) ? 8U : 0U) |
        (motor.enabled ? 16U : 0U) | (motor.fault ? 32U : 0U);
    r->roll = imu.roll_rad; r->rate = imu.roll_rate_rad_s;
    r->wheel_rpm = motor.speed_rpm;
    r->torque = app_control_torque_nm;
    r->roll_ref = app_balance_current_tuning()->upright_rad;
    r->foc = driver_motor_protocol_feedback[0];
    driver_motor_get_diag(&r->can);
    r->prepared = driver_motor_prepared(); r->stopped = driver_motor_stopped();
    r->requested = app_control_balance_requested();
    driver_uart_get_stats(&r->uart);
    r->perf = app_capture_perf();
    r->log_count = history.count; r->log_overwritten = history.overwritten;
    __set_PRIMASK(mask);
}

static void capture_fault(uint32_t source, uint32_t cause)
{
    if (!initialized) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!first_fault.valid) {
        take_report(&first_fault.report);
        first_fault.tuning = *app_balance_current_tuning();
        first_fault.source = source;
        first_fault.cause = cause;
        /* Publication comes last. Runtime clear never clears this record. */
        first_fault.valid = true;
    }
    __set_PRIMASK(mask);
}

void app_debug_mode_changed(uint32_t from, uint32_t to)
{
    event_push(EV_MODE, LOG_INFO, from, to);
}
void app_debug_fault(uint32_t faults)
{
    capture_fault(0U, faults);
    event_push(EV_FAULT, LOG_ERROR, faults, 0U);
}
void app_debug_motor_stop(void)
{
    capture_fault(1U, (uint32_t)driver_motor_diag.first_stop.reason);
    event_push(EV_MOTOR_STOP, LOG_ERROR, (uint32_t)driver_motor_diag.first_stop.reason, 0U);
}
void app_debug_control_request(app_debug_operation_t op, app_debug_source_t source,
    uint32_t id, app_control_request_result_t result)
{
    event_push(EV_REQUEST, result == APP_REQUEST_OK ? LOG_INFO : LOG_WARN,
               id, (uint32_t)op | ((uint32_t)source << 8) | ((uint32_t)result << 16));
}

void app_debug_capture_ready(uint32_t count)
{
    event_push(EV_CAPTURE, LOG_INFO, count, 0U);
}

/* Main-loop output helpers. No formatting runs in interrupt context. */
static void reply(uint32_t id, const char *format, ...)
{
    if (console.head - console.tail == REPLY_COUNT) { ++console.lost; return; }
    char *dst = console.replies[console.head % REPLY_COUNT];
    int prefix = snprintf(dst, REPLY_SIZE, "# R id=%lu ", (unsigned long)id);
    va_list args;
    va_start(args, format);
    int n = vsnprintf(dst + prefix, REPLY_SIZE - (size_t)prefix - 2U, format, args);
    va_end(args);
    if (n < 0 || (size_t)n >= REPLY_SIZE - (size_t)prefix - 2U) {
        snprintf(dst, REPLY_SIZE, "# R id=%lu result=error code=REPLY_TOO_LONG\r\n", (unsigned long)id);
    } else {
        memcpy(dst + prefix + n, "\r\n", 3U);
    }
    ++console.head;
}

static void finish_job(void)
{
    reply(output.id, "result=end");
    output.kind = JOB_NONE;
}
static bool send_line(int length)
{
    return length > 0 && (size_t)length < sizeof(output.line) &&
        driver_uart_write((const uint8_t *)output.line, (uint16_t)length);
}

static const char *mode_name(uint32_t mode)
{
    switch (mode) {
    case APP_CONTROL_STOP: return "STOP";
    case APP_CONTROL_ARMING: return "ARMING";
    case APP_CONTROL_BALANCE: return "BALANCE";
    case APP_CONTROL_FAULT: return "FAULT";
    case APP_CONTROL_PREPARING: return "PREPARING";
    case APP_CONTROL_REAR_TEST: return "REAR_TEST";
    default: return "UNKNOWN";
    }
}

static const char *stop_reason_name(driver_motor_stop_reason_t reason)
{
    switch (reason) {
    case MOTOR_STOP_CAN_ERROR: return "CAN_ERROR";
    case MOTOR_STOP_SCHEDULER_GAP: return "SCHEDULER_GAP";
    case MOTOR_STOP_TX_TIMEOUT: return "TX_TIMEOUT";
    case MOTOR_STOP_FEEDBACK_TIMEOUT: return "FEEDBACK_TIMEOUT";
    case MOTOR_STOP_ACK_TIMEOUT: return "ACK_TIMEOUT";
    case MOTOR_STOP_START_TIMEOUT: return "START_TIMEOUT";
    case MOTOR_STOP_OVERSPEED: return "OVERSPEED";
    case MOTOR_STOP_TX_REJECTED: return "TX_REJECTED";
    case MOTOR_STOP_CONFIRM_TIMEOUT: return "STOP_CONFIRM_TIMEOUT";
    case MOTOR_STOP_BRAKE_TIMEOUT: return "BRAKE_TIMEOUT";
    default: return "OTHER";
    }
}

static const char *fault_name(uint32_t faults)
{
    switch (faults) {
    case APP_FAULT_NONE: return "NONE";
    case APP_FAULT_IMU_TIMEOUT: return "IMU_TIMEOUT";
    case APP_FAULT_MOTOR_TIMEOUT: return "MOTOR_TIMEOUT";
    case APP_FAULT_MOTOR_ERROR: return "MOTOR_ERROR";
    case APP_FAULT_CONTROL: return "CONTROL";
    case APP_FAULT_FALL: return "FALL";
    case APP_FAULT_OVERSPEED: return "OVERSPEED";
    case APP_FAULT_ARMING_TIMEOUT: return "ARMING_TIMEOUT";
    default: return "MULTIPLE_OR_UNKNOWN";
    }
}

static const char *operation_name(app_debug_operation_t op)
{
    static const char *const names[] = {"none", "motor.init", "balance.start", "balance.stop", "fault.clear"};
    return (unsigned)op < sizeof(names) / sizeof(names[0]) ? names[op] : "unknown";
}

static const char *request_name(app_control_request_result_t code)
{
    static const char *const names[] = {
        "OK", "NOT_INITIALIZED", "PARAMETER_UPDATE", "RUN_REQUEST_ACTIVE", "WRONG_MODE",
        "MOTOR_BUSY", "MOTOR_NOT_STOPPED", "MOTOR_NOT_PREPARED", "DRIVER_REJECTED", "DYNAMIC_CONFIG"
    };
    return (unsigned)code < sizeof(names) / sizeof(names[0]) ? names[code] : "UNKNOWN";
}

/* Daily status is deliberately short; detail/fault retain the full snapshot. */
static int format_status(const report_t *r, unsigned stage)
{
    if (stage == 0U) {
        char ack_age[12] = "NA";
        if (r->can.ack_age_ms != UINT32_MAX)
            snprintf(ack_age, sizeof(ack_age), "%lu", (unsigned long)r->can.ack_age_ms);
        return snprintf(output.line, sizeof(output.line),
            "# S status ms=%lu mode=%s faults=0x%lX reason=%s requested=%u prepared=%u enabled=%u stopped=%u motor_fault=%u imu_age_ms=%lu motor_age_ms=%lu ack_age_ms=%s\r\n",
            (unsigned long)r->ms, mode_name(r->mode), (unsigned long)r->faults, fault_name(r->faults),
            r->requested, r->prepared, (r->flags & 16U) != 0U, r->stopped, (r->flags & 32U) != 0U,
            (unsigned long)r->imu_age_ms, (unsigned long)r->motor_age, ack_age);
    }
    return snprintf(output.line, sizeof(output.line),
        "# S motion roll_error_deg=%.6g rate_deg_s=%.6g wheel_rpm=%.6g iq_cmd_ma=%d iq_ma=%d\r\n",
        (double)(r->roll - r->roll_ref) * 57.2957795, (double)r->rate * 57.2957795,
        (double)r->wheel_rpm, (int)r->can.last_control_iq_ma, (int)r->foc.iq_ma);
}

static int format_report(const report_t *r, unsigned stage)
{
    int length;
    if (stage == 0U) {
        length = snprintf(output.line, sizeof(output.line),
            "# S status ms=%lu mode=%s faults=0x%08lX requested=%u prepared=%u stopped=%u flags=0x%02lX imu_age_ms=%lu motor_age_ms=%lu roll_deg=%.6g roll_error_deg=%.6g rate_deg_s=%.6g wheel_rpm=%.6g torque_nm=%.6g\r\n",
            (unsigned long)r->ms, mode_name(r->mode), (unsigned long)r->faults,
            r->requested ? 1U : 0U, r->prepared ? 1U : 0U, r->stopped ? 1U : 0U,
            (unsigned long)r->flags, (unsigned long)r->imu_age_ms, (unsigned long)r->motor_age,
            (double)r->roll * 57.2957795, (double)(r->roll - r->roll_ref) * 57.2957795,
            (double)r->rate * 57.2957795, (double)r->wheel_rpm, (double)r->torque);
    } else if (stage == 1U) {
        length = snprintf(output.line, sizeof(output.line),
            "# S foc state=%u status=0x%04X fault_code=%u iq_cmd_ma=%d iq_ma=%d vq_mv=%d vbus_mv=%u ilimit_ma=%u tx_seq=%u ack_seq=%u setup_op=%u setup_result=%u init_phase=%u req_op=%u req_seq=%u ack_age_ms=%lu\r\n",
            (unsigned)r->can.setup_state, (unsigned)r->foc.status, (unsigned)(r->foc.status >> 8),
            (int)r->can.last_control_iq_ma, (int)r->foc.iq_ma, (int)r->foc.vq_mv, (unsigned)r->foc.vbus_mv, (unsigned)r->foc.ilimit_ma,
            (unsigned)r->can.last_control_sequence, (unsigned)r->foc.applied_control_sequence, (unsigned)r->foc.setup_operation,
            (unsigned)r->foc.setup_result, (unsigned)r->foc.init_phase,
            (unsigned)r->can.request_operation, (unsigned)r->can.request_sequence, (unsigned long)r->can.ack_age_ms);
    } else if (stage == 2U) {
        length = snprintf(output.line, sizeof(output.line),
            "# S can tx_control=%lu tx_setup=%lu tx_stop=%lu tx_fail=%lu rx_valid=%lu rx_bad=%lu errors=%lu psr=0x%08lX ecr=0x%08lX pending=0x%08lX hal_error=0x%08lX\r\n",
            (unsigned long)r->can.tx_control, (unsigned long)r->can.tx_setup,
            (unsigned long)r->can.tx_stop, (unsigned long)r->can.tx_fail,
            (unsigned long)r->can.rx_valid, (unsigned long)r->can.rx_bad,
            (unsigned long)r->can.can_errors, (unsigned long)r->can.protocol_status,
            (unsigned long)r->can.error_counters, (unsigned long)r->can.tx_pending,
            (unsigned long)r->can.hal_error);
    } else if (stage == 3U) {
        const driver_motor_stop_diag_t *f = &r->can.first_stop;
        length = snprintf(output.line, sizeof(output.line),
            "# S motor_stop valid=%lu ms=%lu state=%lu state_age_ms=%lu feedback_age_ms=%lu req_op=%u req_seq=%u goal=%u peer_status=0x%04X peer_op=%u peer_result=%u peer_seq=%u peer_phase=%u peer_limit_ma=%u expected_limit_ma=%u\r\n",
            (unsigned long)f->valid, (unsigned long)f->timestamp_ms, (unsigned long)f->state,
            (unsigned long)f->state_age_ms, (unsigned long)f->feedback_age_ms,
            (unsigned)f->request_operation, (unsigned)f->request_sequence, (unsigned)f->goal,
            (unsigned)f->peer.status, (unsigned)f->peer.setup_operation,
            (unsigned)f->peer.setup_result, (unsigned)f->peer.setup_sequence,
            (unsigned)f->peer.init_phase, (unsigned)f->peer.ilimit_ma, (unsigned)MOTOR_RUN_ILIMIT_MA);
    } else if (stage == 4U) {
        const driver_motor_stop_diag_t *f = &r->can.first_stop;
        length = snprintf(output.line, sizeof(output.line),
            "# S motor_stop_detail valid=%lu reason=%s peer_rpm=%.1f trip_rpm=%.1f ack_age_ms=%lu tx_seq=%u ack_seq=%u iq_cmd_ma=%d iq_ma=%d\r\n",
            (unsigned long)f->valid, stop_reason_name(f->reason),
            (double)f->peer.rpm_x10 * 0.1, (double)WHEEL_TRIP_SPEED_RPM,
            (unsigned long)f->ack_age_ms, (unsigned)f->tx_sequence,
            (unsigned)f->peer.applied_control_sequence, (int)f->iq_cmd_ma, (int)f->peer.iq_ma);
    } else if (stage == 5U) {
        length = snprintf(output.line, sizeof(output.line),
            "# S uart rx_running=%u tx_busy=%u errors=%lu rx_dropped=%lu tx_aborts=%lu log_count=%lu log_overwritten=%lu\r\n",
            r->uart.rx_running ? 1U : 0U, r->uart.tx_busy ? 1U : 0U,
            (unsigned long)r->uart.uart_errors, (unsigned long)r->uart.rx_dropped_bytes,
            (unsigned long)r->uart.tx_aborts, (unsigned long)r->log_count,
            (unsigned long)r->log_overwritten);
    } else {
        const app_capture_perf_t *p = &r->perf;
        length = snprintf(output.line, sizeof(output.line),
            "# S perf available=%u ticks=%lu clock_hz=%lu budget_cycles=%lu period_min_cycles=%lu period_max_cycles=%lu span_max_cycles=%lu overruns=%lu\r\n",
            p->available ? 1U : 0U, (unsigned long)p->ticks, (unsigned long)SystemCoreClock,
            (unsigned long)((SystemCoreClock / 1000U) * CONTROL_PERIOD_MS),
            (unsigned long)p->period_min_cycles, (unsigned long)p->period_max_cycles,
            (unsigned long)p->span_max_cycles, (unsigned long)p->overruns);
    }
    return length;
}

/* Emits at most one line, with explicit gaps when history was overwritten.
 * Unsigned distances make sequence rollover work with a bounded queue. */
static bool emit_event(uint32_t *cursor, uint32_t end)
{
    if (*cursor == end) return true;
    event_t event;
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    uint32_t oldest = history.next - history.count;
    uint32_t distance = history.next - *cursor;
    bool lost = distance > history.count;
    if (!lost) event = history.entries[*cursor % EVENT_COUNT];
    __set_PRIMASK(mask);
    if (lost) {
        uint32_t gap = oldest - *cursor;
        uint32_t remaining = end - *cursor;
        if (gap > remaining) gap = remaining;
        int length = snprintf(output.line, sizeof(output.line), "# E gap=%lu\r\n", (unsigned long)gap);
        if (send_line(length)) *cursor += gap;
        return false;
    }
    if (event.level < history.level) { ++*cursor; return *cursor == end; }
    static const char *const names[] = {"boot", "mode", "fault", "motor_stop",
        "request", "uart", "capture_ready", "input_rejected", "tx_abort"};
    static const char *const levels[] = {"INFO", "WARN", "ERROR"};
    int length;
    if (event.kind == EV_MODE) {
        length = snprintf(output.line, sizeof(output.line), "# E seq=%lu ms=%lu level=%s event=mode from=%s to=%s\r\n",
            (unsigned long)event.sequence, (unsigned long)event.ms, levels[event.level], mode_name(event.a), mode_name(event.b));
    } else if (event.kind == EV_MOTOR_STOP) {
        length = snprintf(output.line, sizeof(output.line), "# E seq=%lu ms=%lu level=ERROR event=motor_stop reason=%s\r\n",
            (unsigned long)event.sequence, (unsigned long)event.ms, stop_reason_name((driver_motor_stop_reason_t)event.a));
    } else if (event.kind == EV_FAULT) {
        length = snprintf(output.line, sizeof(output.line), "# E seq=%lu ms=%lu level=ERROR event=fault cause=0x%lX reason=%s\r\n",
            (unsigned long)event.sequence, (unsigned long)event.ms, (unsigned long)event.a, fault_name(event.a));
    } else if (event.kind == EV_REQUEST) {
        app_debug_operation_t op = (app_debug_operation_t)(event.b & 0xFFU);
        const char *source = ((event.b >> 8) & 0xFFU) == APP_SOURCE_UI ? "ui" : "console";
        uint32_t code = event.b >> 16;
        const char *value = request_name((app_control_request_result_t)code);
        length = snprintf(output.line, sizeof(output.line), "# E seq=%lu ms=%lu level=%s event=%s id=%lu source=%s operation=%s result=%s\r\n",
            (unsigned long)event.sequence, (unsigned long)event.ms, levels[event.level], names[event.kind],
            (unsigned long)event.a, source, operation_name(op), value);
    } else {
        length = snprintf(output.line, sizeof(output.line), "# E seq=%lu ms=%lu level=%s event=%s a=%lu b=%lu\r\n",
            (unsigned long)event.sequence, (unsigned long)event.ms, levels[event.level], names[event.kind],
            (unsigned long)event.a, (unsigned long)event.b);
    }
    if (send_line(length)) ++*cursor;
    return *cursor == end;
}

static void export_fault(void)
{
    int length;
    if (output.stage == 0U) {
        length = snprintf(output.line, sizeof(output.line), "# F valid=%u source=%s cause=0x%lX ms=%lu reason=%s\r\n",
            output.fault.valid ? 1U : 0U, output.fault.source ? "motor" : "control",
            (unsigned long)output.fault.cause, (unsigned long)output.fault.report.ms,
            output.fault.source ? stop_reason_name((driver_motor_stop_reason_t)output.fault.cause) : fault_name(output.fault.cause));
        if (send_line(length)) { ++output.stage; if (!output.fault.valid) finish_job(); }
    } else if (output.stage <= 3U) {
        const app_balance_pid_params_t *p = &output.fault.tuning.loop[output.stage - 1U];
        length = snprintf(output.line, sizeof(output.line), "# F loop=%u kp=%.9g ki=%.9g kd=%.9g limit=%.9g\r\n",
            output.stage - 1U, (double)p->kp, (double)p->ki, (double)p->kd, (double)p->output_limit);
        if (send_line(length)) ++output.stage;
    } else if (output.stage == APP_CAPTURE_HEADER_ROWS) {
        length = snprintf(output.line, sizeof(output.line), "# F upright_rad=%.9g ref_limit_rad=%.9g\r\n",
            (double)output.fault.tuning.upright_rad, (double)output.fault.tuning.roll_reference_limit_rad);
        if (send_line(length)) ++output.stage;
    } else {
        length = format_report(&output.fault.report, output.stage - FAULT_META_ROWS);
        if (send_line(length) && ++output.stage == FAULT_META_ROWS + REPORT_ROWS) finish_job();
    }
}

static void export_check(void)
{
    const app_control_start_check_t *c = &output.check;
    int length;
    if (output.stage == 0U) {
        length = snprintf(output.line, sizeof(output.line), "# S check ready=%u request=%s\r\n",
            c->blockers == 0U && c->request_result == APP_REQUEST_OK, request_name(c->request_result));
    } else {
        static const char *const failures[] = {
            "mode=FAIL need=STOP", "run_request=FAIL need=off", "prepared=FAIL need=motor_init",
            "output_off=FAIL need=fresh_stop_ack", "imu=FAIL need=fresh_finite_data",
            "motor_data=FAIL need=fresh_valid_speed", "motor_fault=FAIL need=clear_fault",
            "angle=FAIL", "speed=FAIL", "faults=FAIL need=clear_fault"
        };
        unsigned bit = output.stage - 1U;
        while (bit < 10U && !(c->blockers & (1U << bit))) ++bit;
        if (bit == 10U) { finish_job(); return; }
        output.stage = bit + 1U;
        if ((1U << bit) == APP_START_ANGLE)
            length = snprintf(output.line, sizeof(output.line), "# S angle=FAIL roll_error_deg=%.6g abs_limit_deg=%.6g\r\n",
                (double)c->roll_error_rad * 57.2957795, (double)BALANCE_ARM_ROLL_RAD * 57.2957795);
        else if ((1U << bit) == APP_START_SPEED)
            length = snprintf(output.line, sizeof(output.line), "# S speed=FAIL wheel_rpm=%.6g abs_limit_rpm=%.6g\r\n",
                (double)c->wheel_rpm, (double)WHEEL_ARM_SPEED_RPM);
        else length = snprintf(output.line, sizeof(output.line), "# S %s\r\n", failures[bit]);
    }
    if (send_line(length)) ++output.stage;
}

/* Console: exact commands, no prefix matching and no dynamic allocation. */
static void control_reply(app_debug_operation_t op, uint32_t id, app_control_request_result_t result)
{
    app_debug_control_request(op, APP_SOURCE_CONSOLE, id, result);
    if (result == APP_REQUEST_OK) {
        reply(id, "result=accepted operation=%s", operation_name(op));
    } else {
        reply(id, "result=error code=%s operation=%s", request_name(result), operation_name(op));
    }
}

typedef enum {
    CMD_HELP, CMD_REAR_HELP, CMD_INFO, CMD_STATUS, CMD_DETAIL, CMD_PERF, CMD_PERF_RESET, CMD_CHECK, CMD_INIT, CMD_START, CMD_STOP,
    CMD_FAULT_SHOW, CMD_FAULT_CLEAR, CMD_FAULT_FORGET, CMD_LOG_SHOW, CMD_LOG_CLEAR,
    CMD_FOLLOW_ON, CMD_FOLLOW_OFF, CMD_LEVEL_INFO, CMD_LEVEL_WARN, CMD_LEVEL_ERROR,
    CMD_CAPTURE_REAR, CMD_CAPTURE_CONTROL, CMD_CAPTURE_IMU, CMD_CAPTURE_LONG, CMD_CAPTURE_STOP,
    CMD_CAPTURE_STATUS, CMD_CAPTURE_FETCH, CMD_CAPTURE_CLEAR,
    CMD_REAR_STREAM_50, CMD_REAR_STREAM_100,
    CMD_STREAM_100, CMD_STREAM_250, CMD_STREAM_500,
    CMD_BIN_100, CMD_BIN_250, CMD_BIN_500, CMD_CANCEL,
    CMD_IDENT_1, CMD_IDENT_2, CMD_IDENT_3, CMD_IDENT_4,
    CMD_IDENT_5, CMD_IDENT_6, CMD_IDENT_7, CMD_IDENT_8,
    CMD_IDENT_9, CMD_IDENT_10,
    CMD_IDENT_11, CMD_IDENT_12, CMD_IDENT_13, CMD_IDENT_14, CMD_IDENT_15, CMD_IDENT_16,
    CMD_IDENT_17, CMD_IDENT_18, CMD_IDENT_19, CMD_IDENT_20, CMD_IDENT_21, CMD_IDENT_22,
    CMD_FILTER_OFF, CMD_FILTER_SHADOW, CMD_FILTER_ON, CMD_FILTER_STATUS,
    CMD_DYNAMIC_OFF, CMD_DYNAMIC_SHADOW, CMD_DYNAMIC_ON, CMD_DYNAMIC_STATUS,
    CMD_SLOW_OFF, CMD_SLOW_SHADOW, CMD_SLOW_ON, CMD_SLOW_STATUS,
    CMD_MOMENTUM_OFF, CMD_MOMENTUM_SHADOW, CMD_MOMENTUM_ON, CMD_MOMENTUM_STATUS,
    CMD_IDENT_RECORD, CMD_MOVING_RECORD, CMD_IDENT_START, CMD_IDENT_ABORT, CMD_IDENT_HEARTBEAT, CMD_IDENT_STATUS
} command_t;
static const struct { const char *name; command_t command; } commands[] = {
    {"help", CMD_HELP}, {"info", CMD_INFO}, {"status", CMD_STATUS}, {"status detail", CMD_DETAIL}, {"check", CMD_CHECK},
    {"perf", CMD_PERF}, {"perf reset", CMD_PERF_RESET},
    {"motor init", CMD_INIT}, {"balance start", CMD_START}, {"balance stop", CMD_STOP},
    {"rear status", CMD_REAR_HELP}, {"rear init", CMD_REAR_HELP}, {"rear arm", CMD_REAR_HELP},
    {"rear torque <Nm> [ms=1000]", CMD_REAR_HELP}, {"rear stop", CMD_REAR_HELP},
    {"rear speed <rpm> [ms; default=continuous]", CMD_REAR_HELP},
    {"rear speed", CMD_REAR_HELP}, {"rear ground <rpm> <ms> [turns]", CMD_REAR_HELP}, {"rear trace brake", CMD_REAR_HELP}, {"rear trace drive", CMD_REAR_HELP}, {"rear trace info", CMD_REAR_HELP},
    {"rear trace roll", CMD_REAR_HELP}, {"rear trace start", CMD_REAR_HELP}, {"rear trace status", CMD_REAR_HELP},
    {"rear trace fetch", CMD_REAR_HELP}, {"rear clear", CMD_REAR_HELP}, {"rear diag", CMD_REAR_HELP},
    {"fault show", CMD_FAULT_SHOW}, {"fault clear", CMD_FAULT_CLEAR}, {"fault forget", CMD_FAULT_FORGET},
    {"log show", CMD_LOG_SHOW}, {"log clear", CMD_LOG_CLEAR},
    {"log follow on", CMD_FOLLOW_ON}, {"log follow off", CMD_FOLLOW_OFF},
    {"log level info", CMD_LEVEL_INFO}, {"log level warn", CMD_LEVEL_WARN}, {"log level error", CMD_LEVEL_ERROR},
    {"capture rear", CMD_CAPTURE_REAR}, {"capture control", CMD_CAPTURE_CONTROL}, {"capture imu", CMD_CAPTURE_IMU}, {"capture long", CMD_CAPTURE_LONG},
    {"capture stop", CMD_CAPTURE_STOP}, {"capture status", CMD_CAPTURE_STATUS},
    {"capture rear stream", CMD_REAR_STREAM_100},
    {"capture rear stream 50", CMD_REAR_STREAM_50}, {"capture rear stream 100", CMD_REAR_STREAM_100},
    {"capture rear stream 50 csv", CMD_REAR_STREAM_50}, {"capture rear stream 100 csv", CMD_REAR_STREAM_100},
    {"capture stream 100", CMD_STREAM_100}, {"capture stream 250", CMD_STREAM_250},
    {"capture stream 500", CMD_STREAM_500},
    {"capture stream 100 csv", CMD_STREAM_100}, {"capture stream 250 csv", CMD_STREAM_250},
    {"capture stream 500 csv", CMD_STREAM_500},
    {"capture stream 100 bin", CMD_BIN_100}, {"capture stream 250 bin", CMD_BIN_250},
    {"capture stream 500 bin", CMD_BIN_500},
    {"capture fetch", CMD_CAPTURE_FETCH}, {"capture clear", CMD_CAPTURE_CLEAR}, {"output cancel", CMD_CANCEL},
    {"ident configure 1", CMD_IDENT_1}, {"ident configure 2", CMD_IDENT_2},
    {"ident configure 3", CMD_IDENT_3}, {"ident configure 4", CMD_IDENT_4},
    {"ident configure 5", CMD_IDENT_5}, {"ident configure 6", CMD_IDENT_6},
    {"ident configure 7", CMD_IDENT_7}, {"ident configure 8", CMD_IDENT_8},
    {"ident configure 9", CMD_IDENT_9}, {"ident configure 10", CMD_IDENT_10},
    {"ident configure 11", CMD_IDENT_11}, {"ident configure 12", CMD_IDENT_12},
    {"ident configure 13", CMD_IDENT_13}, {"ident configure 14", CMD_IDENT_14},
    {"ident configure 15", CMD_IDENT_15}, {"ident configure 16", CMD_IDENT_16},
    {"ident configure 17", CMD_IDENT_17}, {"ident configure 18", CMD_IDENT_18},
    {"ident configure 19", CMD_IDENT_19}, {"ident configure 20", CMD_IDENT_20},
    {"ident configure 21", CMD_IDENT_21}, {"ident configure 22", CMD_IDENT_22},
    {"rate filter off", CMD_FILTER_OFF}, {"rate filter shadow", CMD_FILTER_SHADOW},
    {"rate filter on", CMD_FILTER_ON}, {"rate filter status", CMD_FILTER_STATUS},
    {"balance dynamic off", CMD_DYNAMIC_OFF}, {"balance dynamic shadow", CMD_DYNAMIC_SHADOW},
    {"balance dynamic on", CMD_DYNAMIC_ON}, {"balance dynamic status", CMD_DYNAMIC_STATUS},
    {"balance slow off",CMD_SLOW_OFF},{"balance slow shadow",CMD_SLOW_SHADOW},
    {"balance slow on",CMD_SLOW_ON},{"balance slow status",CMD_SLOW_STATUS},
    {"balance momentum off",CMD_MOMENTUM_OFF},{"balance momentum shadow",CMD_MOMENTUM_SHADOW},
    {"balance momentum on",CMD_MOMENTUM_ON},{"balance momentum status",CMD_MOMENTUM_STATUS},
    {"ident record", CMD_IDENT_RECORD}, {"ident start", CMD_IDENT_START},
    {"ident record moving", CMD_MOVING_RECORD},
    {"ident abort", CMD_IDENT_ABORT}, {"ident heartbeat", CMD_IDENT_HEARTBEAT},
    {"ident status", CMD_IDENT_STATUS}
};

static bool begin_job(job_t next, uint32_t id)
{
    if (output.kind != JOB_NONE) { reply(id, "result=error code=OUTPUT_BUSY hint=output_cancel"); return false; }
    output.kind = next; output.id = id; output.stage = 0U;
    reply(id, "result=ok");
    return true;
}

static bool param_command(char *input,uint32_t id)
{
    if(strncmp(input,"param ",6)) return false;
    if(console.head-console.tail>=REPLY_COUNT-1U) { ++console.lost; ++console.rejected; return true; }
    char *verb=input+6;
    const char *error=NULL;
    if(!strcmp(verb,"show") || !strcmp(verb,"diff") || !strcmp(verb,"fields")) {
        job_t job=!strcmp(verb,"show") ? JOB_CONFIG : !strcmp(verb,"diff") ? JOB_DIFF : JOB_FIELDS;
        if(!begin_job(job,id)) return true;
        output.config=*app_balance_current_tuning(); output.config_revision=app_config_revision();
        output.compare=app_config_draft() ? *app_config_draft() : output.config;
        reply(id,"result=ok revision=%lu id=%08lx draft_source=%u base_revision=%lu saved=%u",
            (unsigned long)output.config_revision,(unsigned long)app_config_id(&output.config),app_config_owner(),
            (unsigned long)app_config_base_revision(),app_storage_has_saved());
        return true;
    }
    if(!strcmp(verb,"begin")) error=app_config_begin(CONFIG_SERIAL);
    else if(!strcmp(verb,"apply")) error=app_config_apply(CONFIG_SERIAL);
    else if(!strcmp(verb,"cancel")) error=app_config_cancel(CONFIG_SERIAL);
    else if(!strcmp(verb,"validate")) error=app_config_draft() ? app_config_validate(app_config_draft()) : "NO_DRAFT";
    else if(!strcmp(verb,"defaults")) error="CONFIRM_REQUIRED_use_param_defaults_confirm";
    else if(!strcmp(verb,"defaults confirm")) error=app_config_defaults(CONFIG_SERIAL);
    else if(!strncmp(verb,"set ",4)) {
        char *field=verb+4,*value=strchr(field,' ');
        if(!value) error="SYNTAX";
        else { *value++=0; error=app_config_set(CONFIG_SERIAL,field,value);
            if(error) { reply(id,"result=error code=%s field=%s",error,field); return true; } }
    } else error="UNKNOWN_PARAM_COMMAND";
    if(error) reply(id,"result=error code=%s",error);
    else reply(id,"result=ok revision=%lu id=%08lx draft_source=%u",(unsigned long)app_config_revision(),
        (unsigned long)app_config_id(app_balance_current_tuning()),app_config_owner());
    return true;
}

static bool profile_command(char *input,uint32_t id)
{
    if(strncmp(input,"profile ",8)) return false;
    if(console.head-console.tail>=REPLY_COUNT-1U) { ++console.lost; ++console.rejected; return true; }
    char *verb=input+8;
    const char *error=NULL;
    if(!strcmp(verb,"slots")) {
        app_balance_tuning_t c; unsigned occupied=0;
        for(unsigned i=1;i<APP_STORAGE_SLOTS;++i) if(app_storage_read_slot(i,&c)) occupied|=1U<<i;
        reply(id,"result=ok slots=1..5 occupied=%u auto_save=1 load_updates_current=1 saved=%u",occupied,app_storage_has_saved()); return true;
    } else if(!strncmp(verb,"save ",5) || !strncmp(verb,"load ",5)) {
        if(verb[5]<'1' || verb[5]>'5' || verb[6]) error="BAD_SLOT";
        else error=verb[0]=='s' ? app_config_save((unsigned)(verb[5]-'0')) : app_config_load((unsigned)(verb[5]-'0'));
    } else error="UNKNOWN_PROFILE_COMMAND";
    if(error) reply(id,"result=error code=%s",error);
    else reply(id,"result=ok revision=%lu id=%08lx draft_source=%u",(unsigned long)app_config_revision(),
        (unsigned long)app_config_id(app_balance_current_tuning()),app_config_owner());
    return true;
}

static const char *motor_setup_result_name(uint8_t code)
{
    static const char *const base[]={"NONE","PENDING","BUSY","OK","REJECTED","FAILED","CANCELLED"};
    static const char *const init[]={"INIT_BUSY","INIT_CANCELLED","CONTROL_UNHEALTHY",
        "POWER_LOCK","NOT_STOPPED","FOC_FAULT","ENCODER_READ","SPEED_INVALID",
        "NOT_STATIONARY","ADC_ZERO","ADC_READ","VBUS_RANGE","ZERO_RESIDUAL","CHECK_START"};
    if (code < sizeof(base)/sizeof(base[0])) return base[code];
    if (code >= 16U && code-16U < sizeof(init)/sizeof(init[0])) return init[code-16U];
    return "UNKNOWN";
}

/* Only a header and one sample are buffered on the main board. CAN word
 * transactions are asynchronous; UART backpressure never drops a sample. */
static struct {
    unsigned operation, phase, word;
    uint16_t generation, samples;
    uint32_t header[11], point[7], crc;
    bool waiting, extended;
} rear_trace;

static void rear_trace_error(uint32_t code)
{
    static const char *const errors[]={"NONE","UNSUPPORTED","BUSY","STOP_AND_CAPTURE_FIRST",
        "CAPTURE_CHANGED","BAD_INDEX","START_REJECTED","PROTOCOL","CAN_TIMEOUT"};
    driver_motor_trace_cancel();
    reply(output.id,"result=error rear_trace=1 code=%s detail=%lu incomplete=1",
          code<9U ? errors[code] : "BAD_METADATA",(unsigned long)code);
    output.kind=JOB_NONE;
}

static bool rear_trace_word(uint16_t word, uint32_t *value)
{
    if (!rear_trace.waiting) {
        if (!driver_motor_trace_request(word,rear_trace.generation)) { rear_trace_error(2U); return false; }
        rear_trace.waiting=true;
    }
    unsigned state=driver_motor_trace_poll(value);
    if (state==1U) return false;
    rear_trace.waiting=false;
    driver_motor_trace_cancel();
    if (state!=2U) { rear_trace_error(state==3U ? *value : 8U); return false; }
    return true;
}

static void rear_trace_crc(uint32_t value)
{
    for (unsigned byte=0;byte<4U;++byte) {
        rear_trace.crc^=(value>>(8U*byte))&255U;
        for (unsigned bit=0;bit<8U;++bit)
            rear_trace.crc=(rear_trace.crc>>1) ^ ((rear_trace.crc&1U) ? 0xedb88320U : 0U);
    }
}

static void rear_trace_process(void)
{
    uint32_t value;
    if (rear_trace.phase==0U) {
        if (!rear_trace_word(0xfffeU,&value)) return;
        rear_trace.generation=(uint16_t)(value>>16);
        rear_trace.samples=(uint16_t)(value&1023U);
        rear_trace.extended=(value&0x8000U)!=0U;
        if (!(value&0x2000U)) { rear_trace_error(1U); return; }
        if (rear_trace.operation==0U) {
            reply(output.id,"result=ok rear_trace=1 state=%lu samples=%u readable=%lu generation=%u rolling=%lu drive_info_query=1",
                  (unsigned long)((value>>10)&3U),rear_trace.samples,
                  (unsigned long)((value>>12)&1U),rear_trace.generation,(unsigned long)((value>>14)&1U));
            finish_job(); return;
        }
        if (rear_trace.operation==2U && (!(value&0x1000U) || rear_trace.samples>512U)) {
            rear_trace_error(3U); return;
        }
        rear_trace.phase=1U;
    }
    if (rear_trace.operation==6U) {
        if (!rear_trace_word(0xfff9U,&value)) return;
        reply(output.id,"result=ok generation=%u launch_observed=%u launch_eligible=%u brake_peak_mv=%u",
              rear_trace.generation,(unsigned)((value>>17)&1U),(unsigned)((value>>16)&1U),
              (unsigned)(value&65535U));
        finish_job();
        return;
    }
    if (rear_trace.operation==1U || rear_trace.operation>=3U) {
        uint16_t word = rear_trace.operation==5U ? 0xfffaU : rear_trace.operation==4U ? 0xfffbU : rear_trace.operation==3U ? 0xfffcU : 0xffffU;
        if (!rear_trace_word(word,&value)) return;
        reply(output.id,"result=ok rear_trace=%s generation=%lu period_ms=%u capacity=512 motor_command=unchanged",
              rear_trace.operation==5U ? "drive" : rear_trace.operation==4U ? "brake" : rear_trace.operation==3U ? "rolling" : "started",
              (unsigned long)value, rear_trace.operation==5U ? 24U : 4U);
        finish_job(); return;
    }
    if (rear_trace.phase==1U) {
        if (!rear_trace_word((uint16_t)rear_trace.word,&value)) return;
        rear_trace.header[rear_trace.word++]=value; rear_trace_crc(value);
        if (rear_trace.word<11U) return;
        const uint32_t *h=rear_trace.header;
        if (h[0]!=1U || h[1]!=2U || h[2]!=rear_trace.samples || h[3]!=512U || (h[4]!=4U && h[4]!=24U) ||
            h[5]!=1U || !h[6] || (h[10]!=1U && h[10]!=UINT32_MAX)) { rear_trace_error(9U); return; }
        rear_trace.phase=2U;
    }
    if (rear_trace.phase==2U) {
        const uint32_t *h=rear_trace.header;
        int n=snprintf(output.line,sizeof(output.line),
            "OK SPEEDTRACE source=rear_can generation=%u supported=1 state=2 samples=%lu capacity=%lu period_ms=%lu readable=1 cpr=%lu zero=%lu edir=%ld limit_ma=%lu fault=%lu schema=%u\r\n",
            rear_trace.generation,(unsigned long)h[2],(unsigned long)h[3],(unsigned long)h[4],
            (unsigned long)h[6],(unsigned long)h[7],(long)(int32_t)h[10],(unsigned long)h[8],(unsigned long)h[9],rear_trace.extended ? 2U : 1U);
        if (send_line(n)) rear_trace.phase=3U;
        return;
    }
    if (rear_trace.phase==3U) {
        if (driver_uart_puts(rear_trace.extended ?
            "SPEEDTRACE_CSV index,t_ms,encoder,rpm_x10,target_x10,i_ma,cmd_ma,ref_ma,iq_ma,id_ma,adc_age_ms,filtered_rpm_x10,p_ma\r\n" :
            "SPEEDTRACE_CSV index,t_ms,encoder,rpm_x10,target_x10,i_ma,cmd_ma,ref_ma,iq_ma,id_ma,adc_age_ms\r\n"))
            rear_trace.phase=4U;
        return;
    }
    if (rear_trace.phase==4U && output.row<rear_trace.samples) {
        unsigned part=(rear_trace.word-11U)%6U;
        if (!rear_trace_word((uint16_t)rear_trace.word,&value)) return;
        rear_trace.point[part]=value; rear_trace_crc(value); ++rear_trace.word;
        if (part<5U) return;
        rear_trace.phase=rear_trace.extended ? 7U : 5U;
    }
    if (rear_trace.phase==7U) {
        if (!rear_trace_word((uint16_t)(0x8000U+output.row),&value)) return;
        rear_trace.point[6]=value; rear_trace_crc(value);
        rear_trace.phase=5U;
    }
    if (rear_trace.phase==5U) {
        const uint32_t *p=rear_trace.point;
        int n=snprintf(output.line,sizeof(output.line),"SPEEDTRACE_ROW %lu,%lu,%u,%ld,%d,%ld,%ld,%ld,%ld,%ld,%u",
            (unsigned long)output.row,(unsigned long)p[0],(unsigned)(p[2]&65535U),(long)(int32_t)p[1],
            (int)(int16_t)(p[5]>>16),(long)(int16_t)p[3]*10L,(long)(int16_t)(p[3]>>16)*10L,
            (long)(int16_t)p[5]*10L,(long)(int16_t)p[4]*10L,(long)(int16_t)(p[4]>>16)*10L,
            (unsigned)(p[2]>>16));
        if (n<0 || (size_t)n>=sizeof(output.line)) { rear_trace_error(9U); return; }
        n+=snprintf(output.line+n,sizeof(output.line)-(size_t)n,
            rear_trace.extended ? ",%d,%ld\r\n" : "\r\n",
            (int)(int16_t)p[6],(long)(int16_t)(p[6]>>16)*10L);
        if (send_line(n)) { ++output.row; rear_trace.phase=4U; }
        return;
    }
    if (rear_trace.phase==4U && output.row==rear_trace.samples) {
        if (!rear_trace_word(0xfffeU,&value)) return;
        if ((uint16_t)(value>>16)!=rear_trace.generation || !(value&0x1000U) ||
            (value&1023U)!=rear_trace.samples) { rear_trace_error(4U); return; }
        rear_trace.phase=6U;
    }
    if (rear_trace.phase==6U) {
        int n=snprintf(output.line,sizeof(output.line),"OK SPEEDTRACE END samples=%u crc32=%08lx\r\n",
                       rear_trace.samples,(unsigned long)(rear_trace.crc^UINT32_MAX));
        if (send_line(n)) finish_job();
    }
}

static bool rear_command(char *input, uint32_t id)
{
    if (strncmp(input, "rear ", 5)) return false;
    const char *verb = input + 5;
    /* STOP must execute even when the reply queue is full. */
    unsigned reply_slots = !strcmp(verb, "diag") ? 2U : 1U;
#ifdef REAR_UART
    if (!strcmp(verb, "diag")) ++reply_slots; /* Additional UART diagnostics line. */
#endif
    if (strcmp(verb, "stop") && console.head-console.tail + reply_slots >= REPLY_COUNT) {
        ++console.lost; ++console.rejected; return true;
    }
    const char *error = NULL;
    if (!strncmp(verb,"trace ",6)) {
        const char *action=verb+6;
        unsigned op=!strcmp(action,"status") ? 0U : !strcmp(action,"start") ? 1U : !strcmp(action,"fetch") ? 2U : !strcmp(action,"roll") ? 3U : !strcmp(action,"brake") ? 4U : !strcmp(action,"drive") ? 5U : !strcmp(action,"info") ? 6U : 7U;
        if (op==7U) reply(id,"result=error code=SYNTAX hint=rear_trace_start_roll_brake_drive_info_status_fetch");
        else if (op==2U && !driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL))
            reply(id,"result=error code=REAR_STOP_FIRST");
        else if (begin_job(JOB_REAR_TRACE,id)) {
            memset(&rear_trace,0,sizeof(rear_trace)); rear_trace.operation=op; rear_trace.crc=UINT32_MAX;
            output.row=0U; driver_motor_trace_cancel();
        }
        return true;
    }
#ifdef REAR_UART
    if (!strcmp(verb,"phase") || !strcmp(verb,"phase zeros")) {
        uint8_t d[28]; uint32_t age;
        if (!driver_motor_rear_phase(d,&age)) reply(id,"result=error code=REAR_PHASE_UNSEEN");
        else if (!strcmp(verb,"phase zeros"))
            reply(id,"result=ok age_ms=%lu valid=%u median=%d moving_zero=%d still_zeros=%d,%d,%d span=%u max_diff=%u still_gap_max=%u return_leg_err=%d reject=0x%02x",
                (unsigned long)age,d[1],(int16_t)(d[6]|d[7]<<8),(int16_t)(d[8]|d[9]<<8),
                (int16_t)(d[18]|d[19]<<8),(int16_t)(d[20]|d[21]<<8),(int16_t)(d[22]|d[23]<<8),
                d[10]|d[11]<<8,d[12]|d[13]<<8,d[26]|d[27]<<8,(int16_t)(d[24]|d[25]<<8),d[2]);
        else reply(id,"result=ok link=UART age_ms=%lu scan=%u valid=%u reject=0x%02x zero=%u median=%d moving_zero=%d span=%u max_diff=%u ms=%u",
            (unsigned long)age,d[0],d[1],d[2],d[4]|d[5]<<8,(int16_t)(d[6]|d[7]<<8),
            (int16_t)(d[8]|d[9]<<8),d[10]|d[11]<<8,d[12]|d[13]<<8,d[14]|d[15]<<8);
        return true;
    }
#endif
    if (!strcmp(verb, "status")) {
        uint32_t mask = __get_PRIMASK(); __disable_irq();
        driver_motor_feedback_t f = driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL];
        driver_motor_protocol_feedback_t p = driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL];
        bool prepared = driver_motor_prepared_for(DRIVER_MOTOR_REAR_WHEEL);
        bool stopped = driver_motor_stopped_for(DRIVER_MOTOR_REAR_WHEEL);
        uint32_t now = HAL_GetTick();
        __set_PRIMASK(mask);
        reply(id, "result=ok rear=1 prepared=%u stopped=%u enabled=%u fault=%u age_ms=%lu rpm=%.6g iq_ma=%ld limit_ma=%u op=%u result_code=%u phase=%u cause=%s",
            prepared, stopped, f.enabled, f.fault,
            (unsigned long)(f.valid ? now-f.timestamp_ms : UINT32_MAX),
            (double)(f.valid && now-f.timestamp_ms <= MOTOR_REAR_FEEDBACK_TIMEOUT_MS ? f.speed_rpm : NAN),
            (long)p.iq_ma, p.ilimit_ma, p.setup_operation, p.setup_result, p.init_phase,
            motor_setup_result_name(p.setup_result));
        return true;
    } else if (!strcmp(verb, "diag")) {
        driver_motor_diag_t d; driver_motor_get_diag_for(DRIVER_MOTOR_REAR_WHEEL, &d);
        driver_motor_protocol_feedback_t p;
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        p=driver_motor_protocol_feedback[DRIVER_MOTOR_REAR_WHEEL];
        __set_PRIMASK(mask);
        reply(id, "result=ok rear=1 "
#ifdef REAR_UART
            "link=UART "
#endif
            "state=%lu tx=%lu rx=%lu bad=%lu can_errors=%lu ack_age_ms=%lu iq_cmd_ma=%ld stop_valid=%lu stop=%s peer_status=0x%04X",
            (unsigned long)d.setup_state, (unsigned long)d.tx_control, (unsigned long)d.rx_valid,
            (unsigned long)d.rx_bad, (unsigned long)d.can_errors, (unsigned long)d.ack_age_ms,
            (long)d.last_control_iq_ma, (unsigned long)d.first_stop.valid,
            stop_reason_name(d.first_stop.reason), d.first_stop.peer.status);
        if (!driver_motor_feedback[DRIVER_MOTOR_REAR_WHEEL].valid) {
            reply(id, "result=ok rear=1 link=UNSEEN foc_fault=unknown vbus_mv=unknown");
        } else reply(id, "result=ok rear=1 current_status=0x%04X foc_fault=%u vbus_mv=%u op=%u result_code=%u cause=%s first_op=%u first_result=%u first_cause=%s",
            p.status, p.status>>8, p.vbus_mv, p.setup_operation, p.setup_result,
            motor_setup_result_name(p.setup_result), d.first_stop.peer.setup_operation,
            d.first_stop.peer.setup_result, motor_setup_result_name(d.first_stop.peer.setup_result));
        reply(id, "result=ok rear=1 control_mode=%s rpm_cmd_x10=%ld first_mode=%s first_rpm_cmd_x10=%ld tx_setup=%lu tx_stop=%lu first_ack_ms=%lu first_fb_ms=%lu first_tx=%u first_ack=%u",
            d.speed_mode ? "FOC_SPEED" : "CURRENT", (long)d.last_control_rpm_x10,
            d.first_stop.speed_mode ? "FOC_SPEED" : "CURRENT", (long)d.first_stop.speed_cmd_rpm_x10,
            (unsigned long)d.tx_setup, (unsigned long)d.tx_stop,
            (unsigned long)d.first_stop.ack_age_ms, (unsigned long)d.first_stop.feedback_age_ms,
            d.first_stop.tx_sequence, d.first_stop.peer.applied_control_sequence);
#ifdef REAR_UART
        RearSerialErrors errors;
        RearSerialGetErrors(&errors);
        reply(id, "result=ok rear=1 rx_dma=1 ore=%lu fe=%lu ne=%lu pe=%lu packet_bad=%lu dma_late=%lu dma_error=%lu",
              (unsigned long)errors.overrun, (unsigned long)errors.framing, (unsigned long)errors.noise,
              (unsigned long)errors.parity, (unsigned long)errors.bad_packet,
              (unsigned long)errors.dma_late, (unsigned long)errors.dma_error);
#endif
        return true;
    } else if (!strcmp(verb, "speed")) {
        app_control_rear_status_t s = app_control_rear_status();
        reply(id, "result=ok rear=1 controller=FOC speed_active=%u ready=%u serial=%u host_inhibited=%u target_rpm=%.6g period_ms=%u tuning=foc_default continuous=%u set_rpm=%.6g",
            s.speed_active, s.ready, s.serial, s.host_inhibited, (double)s.target_rpm,
            MOTOR_REAR_CONTROL_MS,s.continuous,(double)s.setpoint_rpm);
        return true;
    } else if (!strcmp(verb, "init")) error = app_control_rear_prepare();
    else if (!strcmp(verb, "arm")) error = app_control_rear_arm();
    else if (!strcmp(verb, "stop")) app_control_rear_stop();
    else if (!strcmp(verb, "clear")) error = app_control_rear_clear();
    else if (!strncmp(verb, "torque ", 7) || !strncmp(verb, "speed ", 6) || !strncmp(verb, "ground ", 7)) {
        bool ground = !strncmp(verb, "ground ", 7);
        bool speed = !strncmp(verb, "speed ", 6);
        const char *value_start = verb + (speed ? 6 : 7);
        char *end;
        errno = 0;
        float torque = strtof(value_start, &end);
        float turns = 0.0f;
        unsigned long duration = (speed || ground) ? 0U : 1000U;
        if (errno || end == value_start || !isfinite(torque)) error = "REAR_RANGE";
        else if (*end) {
            if (*end != ' ' || end[1] < '0' || end[1] > '9') error = "SYNTAX";
            else {
                const char *value = end+1;
                errno = 0; duration = strtoul(value, &end, 10);
                if (!errno && ground && *end == ' ') {
                    value = end + 1;
                    turns = strtof(value, &end);
                    if (end == value || !isfinite(turns) || turns <= 0) error = "REAR_RANGE";
                }
                if (errno || *end || duration == 0U || duration > MOTOR_REAR_TEST_MAX_MS) error = "REAR_RANGE";
            }
        }
        if (!error) error = ground ? app_control_rear_ground_distance(torque, (uint32_t)duration, turns) :
                            speed ? app_control_rear_speed(torque, (uint32_t)duration) :
                                   app_control_rear_torque(torque, (uint32_t)duration);
    } else error = "UNKNOWN_REAR_COMMAND";
    if (error) reply(id, "result=error rear=1 code=%s", error);
    else reply(id, "result=ok rear=1 accepted=1");
    return true;
}

static void dispatch(char *input)
{
    /* Normalize whitespace in place, preserving token boundaries. */
    char *out = input;
    bool space = false;
    for (char *p = input; *p; ++p) {
        if (*p == ' ' || *p == '\t') { space = out != input; continue; }
        if (space) *out++ = ' ';
        *out++ = *p; space = false;
    }
    *out = '\0';
    if (!*input) return;
    uint32_t id = 0U;
    if (*input == '@') {
        ++input;
        if (*input < '0' || *input > '9') { reply(0U, "result=error code=BAD_ID"); return; }
        while (*input >= '0' && *input <= '9') {
            uint32_t digit = (uint32_t)(*input++ - '0');
            if (id > (UINT32_MAX - digit) / 10U) { reply(0U, "result=error code=BAD_ID"); return; }
            id = id * 10U + digit;
        }
        if (*input++ != ' ') { reply(id, "result=error code=BAD_COMMAND"); return; }
    }
#if APP_BALANCE_LATENCY
    if (!strcmp(input, "latency arm")) {
        driver_motor_latency_arm();
        reply(id, "result=ok latency=armed");
        return;
    }
    if (!strcmp(input, "latency end")) {
        driver_motor_latency_end();
        reply(id, "result=ok latency=frozen");
        return;
    }
    if (!strcmp(input, "latency count")) {
        reply(id, "result=ok rows=%u", driver_motor_latency_count());
        return;
    }
    if (!strncmp(input, "latency row ", 12)) {
        char *end;
        unsigned long i = strtoul(input + 12, &end, 10);
        driver_motor_latency_t r;
        if (*end || end == input + 12 || !driver_motor_latency_read(i, &r))
            reply(id, "result=error code=LATENCY_ROW");
        else
            reply(id, "result=ok row=%lu session=%u seq=%u iq=%d imu=%lu pub_tick=%lu tick_ready=%lu ready_req=%lu req_sof=%u req_ack=%u req_cycle=%lu replaced=%lu",
                  i, r.session, r.sequence, (int)r.iq_2ma * 2, (unsigned long)r.imu_sequence,
                  (unsigned long)r.publish_to_tick_cycles, (unsigned long)r.tick_to_ready_cycles, (unsigned long)r.ready_to_request_cycles,
                  r.request_to_sof_us, r.request_to_ack_us, (unsigned long)r.request_cycle, (unsigned long)r.replaced_torque);
        return;
    }
#endif
    if (!strncmp(input,"capture mark ",13)) {
        char *end; errno=0;
        unsigned long label=strtoul(input+13,&end,10);
        bool valid=input[13]>='0' && input[13]<='9' && !*end && !errno && label<=UINT32_MAX;
        bool ok=valid && app_capture_mark((uint32_t)label);
        reply(id,ok ? "result=ok marker=%lu" : "result=error code=MARK_REJECTED marker=%lu",label);
        return;
    }
    if(rear_command(input,id) || param_command(input,id) || profile_command(input,id)) return;
    const size_t n = sizeof(commands) / sizeof(commands[0]);
    size_t index;
    for (index = 0U; index < n; ++index) if (strcmp(input, commands[index].name) == 0) break;
    if (index == n) { reply(id, "result=error code=UNKNOWN_COMMAND hint=help"); return; }
    command_t cmd = commands[index].command;
    /* Never execute an ordinary command whose reply cannot be queued. STOP
     * remains actionable during TX congestion; a loss counter exposes replies
     * that cannot be retained. No deferred executable command queue exists. */
    if (console.head - console.tail >= REPLY_COUNT - 1U && cmd != CMD_STOP &&
        cmd != CMD_IDENT_ABORT && cmd != CMD_IDENT_HEARTBEAT &&
        cmd != CMD_CAPTURE_STOP && cmd != CMD_CANCEL) {
        ++console.lost;
        ++console.rejected;
        return;
    }
    switch (cmd) {
    case CMD_REAR_HELP: reply(id, "result=error code=SYNTAX"); break;
    case CMD_MOMENTUM_OFF: case CMD_MOMENTUM_SHADOW: case CMD_MOMENTUM_ON: {
        const char *e=app_config_quick("momentum.mode",cmd==CMD_MOMENTUM_OFF ? "off" : cmd==CMD_MOMENTUM_SHADOW ? "shadow" : "on");
        if(e) { reply(id,"result=error code=%s",e); break; }
    }
    /* fall through */
    case CMD_MOMENTUM_STATUS: {
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        app_momentum_debug_t m=app_balance_debug.momentum;
        unsigned mode=(unsigned)app_balance_current_tuning()->momentum.mode;
        __set_PRIMASK(mask);
        reply(id,"result=ok momentum=%u mean_rpm=%.5g trend_rpm_s=%.5g pos=%.5g neg=%.5g eta_s=%.5g gain=%.5g cand_rad_s=%.5g act_rad_s=%.5g flags=%lu",
            mode,(double)m.mean_rpm,(double)m.trend_rpm_s,(double)m.positive_margin_rpm,(double)m.negative_margin_rpm,
            (double)((m.flags&APP_MOMENTUM_OUTWARD) ? m.outward_horizon_s:NAN),(double)m.gain,
            (double)m.candidate_rate_rad_s,(double)m.applied_rate_rad_s,(unsigned long)m.flags);
        break;
    }
    case CMD_SLOW_OFF: case CMD_SLOW_SHADOW: case CMD_SLOW_ON: {
        const char *e=app_config_quick("slow.mode",cmd==CMD_SLOW_OFF ? "off" : cmd==CMD_SLOW_SHADOW ? "shadow" : "on");
        if(e) { reply(id,"result=error code=%s",e); break; }
    }
    /* fall through */
    case CMD_SLOW_STATUS: {
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        app_balance_debug_t s=app_balance_debug;
        float mode=app_balance_current_tuning()->slow.mode;
        __set_PRIMASK(mask);
        reply(id,"result=ok slow=%u applied_rad=%.9g next_rad=%.9g wheel_lp_rad_s=%.9g quiet_ms=%.9g flags=%lu",
            (unsigned)mode,(double)s.slow_applied_rad,(double)s.slow_next_rad,(double)s.slow_wheel_rad_s,
            (double)s.slow_quiet_ms,(unsigned long)s.slow_flags);
        break;
    }
    case CMD_DYNAMIC_OFF: case CMD_DYNAMIC_SHADOW: case CMD_DYNAMIC_ON: {
        const char *e=app_config_quick("dynamic.mode",cmd==CMD_DYNAMIC_OFF ? "off" : cmd==CMD_DYNAMIC_SHADOW ? "shadow" : "on");
        if(e) { reply(id,"result=error code=%s",e); break; }
        /* fall through to actual status */
    }
    /* fall through */
    case CMD_DYNAMIC_STATUS: {
        const app_balance_tuning_t *c=app_balance_current_tuning();
        reply(id,"result=ok dynamic=%u version=%u k=%.9g w=%.9g rate_high=%.9g rate_low=%.9g cutoff_hz=%.9g",
            app_balance_dynamic_mode(),APP_DYNAMIC_VERSION,(double)c->dynamic.k,(double)c->dynamic.w,
            (double)c->dynamic.rate_high,(double)c->dynamic.rate_low,(double)c->dynamic.cutoff_hz);
        break;
    }
    case CMD_FILTER_OFF: case CMD_FILTER_SHADOW: case CMD_FILTER_ON: {
        const char *e=app_config_quick("filter.rate.mode",cmd==CMD_FILTER_OFF ? "off" : cmd==CMD_FILTER_SHADOW ? "shadow" : "on");
        if(e) { reply(id,"result=error code=%s",e); break; }
    }
    /* fall through */
    case CMD_FILTER_STATUS:
        reply(id,"result=ok rate_filter=%u cutoff_hz=%.9g persistent=save_required",app_balance_rate_filter_mode(),
            (double)app_balance_current_tuning()->filter.cutoff_hz); break;
    case CMD_IDENT_1: case CMD_IDENT_2: case CMD_IDENT_3: case CMD_IDENT_4:
    case CMD_IDENT_5: case CMD_IDENT_6: case CMD_IDENT_7: case CMD_IDENT_8:
    case CMD_IDENT_9: case CMD_IDENT_10: case CMD_IDENT_11: case CMD_IDENT_12:
    case CMD_IDENT_13: case CMD_IDENT_14: case CMD_IDENT_15: case CMD_IDENT_16:
    case CMD_IDENT_17: case CMD_IDENT_18: case CMD_IDENT_19: case CMD_IDENT_20: case CMD_IDENT_21: case CMD_IDENT_22: {
#if APP_IDENTIFICATION_ENABLE
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        app_capture_status_t cs=app_capture_status();
        bool ok=app_control_mode == APP_CONTROL_STOP && !app_control_balance_requested() &&
                !app_fault_flags && driver_motor_stopped() &&
                cs.state != APP_CAPTURE_RUNNING && cs.state != APP_CAPTURE_STREAMING && cs.state != APP_CAPTURE_DRAINING;
        if (ok) ok=app_identify_configure((uint8_t)(cmd-CMD_IDENT_1+1U));
        __set_PRIMASK(mask);
        reply(id, ok ? "result=ok ident=configured profile=%u" : "result=error code=IDENT_STOP_FIRST", (unsigned)(cmd-CMD_IDENT_1+1U));
#else
        reply(id, "result=error code=IDENT_DISABLED");
#endif
        break;
    }
    case CMD_IDENT_RECORD: case CMD_MOVING_RECORD: {
#if !APP_IDENTIFICATION_ENABLE
        reply(id, "result=error code=IDENT_DISABLED");
        break;
#else
        if (output.kind != JOB_NONE) { reply(id,"result=error code=OUTPUT_BUSY"); break; }
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        bool ok=app_identify_snapshot().phase == IDENT_PREPARED &&
            (cmd==CMD_MOVING_RECORD ? app_capture_moving_start() : app_capture_identification_start());
        __set_PRIMASK(mask);
        if (!ok) { reply(id,"result=error code=IDENT_CONFIGURE_FIRST"); break; }
        memset(&binary,0,sizeof(binary)); binary.pending=true;
        output.kind=JOB_STREAM; output.id=id; output.stage=0U;
        reply(id,"result=ok format=bin binary_protocol=%u frame_bytes=%u sample_schema=%u moving=%u",
              app_capture_binary_schema()>=5U ? 3U : 1U,
              app_capture_binary_frame_bytes(),app_capture_binary_schema(),app_capture_moving());
        break;
#endif
    }
    case CMD_IDENT_START: {
#if !APP_IDENTIFICATION_ENABLE
        reply(id, "result=error code=IDENT_DISABLED");
        break;
#else
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        const app_balance_tuning_t *t=app_balance_current_tuning();
        bool pure=true;
        for (unsigned i=0; i<3U; ++i)
            if (!isfinite(t->loop[i].kp) || t->loop[i].kp <= 0.0f ||
                t->loop[i].ki != 0.0f || t->loop[i].kd != 0.0f) pure=false;
        uint32_t now=HAL_GetTick();
        uint16_t status=driver_motor_protocol_feedback[0].status;
        float rpm=driver_motor_feedback[0].speed_rpm;
        const char *reason=NULL;
        if (!pure && app_balance_dynamic_mode()!=2) reason="PURE_P_REQUIRED";
        else if (!id) reason="REQUEST_ID_REQUIRED";
        else if (!binary.active || binary.ending || binary.text_length ||
                 output.stage < APP_CAPTURE_HEADER_ROWS+2U) reason="STREAM_NOT_READY";
        else if (app_control_mode != APP_CONTROL_BALANCE || !app_control_balance_requested()) reason="NOT_BALANCING";
        else if (app_fault_flags) reason="APP_FAULT";
        else if (app_control_rear_status().speed_active) reason="REAR_ACTIVE";
        else if ((reason=app_capture_identification_blocker()) != NULL) { /* Report the capture guard. */ }
        else if (!driver_imu_data.valid || now-driver_imu_data.timestamp_ms > IMU_TIMEOUT_MS) reason="IMU_NOT_FRESH";
        else if (!driver_motor_feedback[0].valid || now-driver_motor_feedback[0].timestamp_ms > MOTOR_TIMEOUT_MS) reason="MOTOR_NOT_FRESH";
        else if (!driver_motor_feedback[0].enabled || driver_motor_feedback[0].fault || (status & 0xE7U) != 0xE7U) reason="MOTOR_NOT_RUNNING";
        else if (!isfinite(rpm)) reason="INVALID_WHEEL_SPEED";
        else if (fabsf(rpm) >= IDENT_START_SPEED_LIMIT_RPM) reason="WHEEL_SPEED";
        if (!reason) {
            app_identify_recording(true);
            if (!app_identify_start(id,now)) reason="PHASE_NOT_PREPARED";
        }
        __set_PRIMASK(mask);
        if (!reason) reply(id,"result=accepted ident=baseline run_id=%lu",(unsigned long)id);
        else reply(id,"result=error code=IDENT_NOT_READY reason=%s wheel_rpm=%.6g start_limit_rpm=%.6g",
                   reason,(double)rpm,(double)IDENT_START_SPEED_LIMIT_RPM);
        break;
#endif
    }
    case CMD_IDENT_ABORT: {
#if !APP_IDENTIFICATION_ENABLE
        reply(id, "result=error code=IDENT_DISABLED");
        break;
#else
        uint32_t mask=__get_PRIMASK(); __disable_irq(); app_identify_abort(IDENT_USER); __set_PRIMASK(mask);
        reply(id,"result=ok ident=cancelled balance=unchanged"); break;
#endif
    }
    case CMD_IDENT_HEARTBEAT: {
#if !APP_IDENTIFICATION_ENABLE
        reply(id, "result=error code=IDENT_DISABLED");
        break;
#else
        uint32_t mask=__get_PRIMASK(); __disable_irq(); app_identify_heartbeat(HAL_GetTick()); __set_PRIMASK(mask);
        reply(id,"result=ok ident=heartbeat"); break;
#endif
    }
    case CMD_IDENT_STATUS: {
#if !APP_IDENTIFICATION_ENABLE
        reply(id, "result=error code=IDENT_DISABLED");
        break;
#else
        uint32_t mask=__get_PRIMASK(); __disable_irq(); app_identify_snapshot_t s=app_identify_snapshot(); __set_PRIMASK(mask);
        reply(id,"result=ok ident_phase=%u ident_reason=%u profile=%u run_id=%lu ident_tick=%lu baseline_rad=%.9g",
            (unsigned)s.phase,(unsigned)s.reason,s.profile,(unsigned long)s.run_id,(unsigned long)s.tick,(double)s.baseline_rad);
        break;
#endif
    }
    case CMD_HELP:
        reply(id,"result=help param=show,fields,begin,set,defaults,diff,validate,apply,cancel profile=slots,save,load");
        reply(id,"result=help usage=param_set_<field>_<value> reset=param_defaults_confirm slots=1..5 param_apply=save_current profile_load=save_current slow=off,shadow,on momentum=off,shadow,on");
        (void)begin_job(JOB_HELP,id); break;
    case CMD_INFO:
        reply(id, "result=ok protocol=3 can_protocol=5 rear_trace_protocol=1 rear_trace_roll=1 rear_trace_fields=2 rear_stream=1 rear_continuous=1 rear_ui=1 app=balance uart=%u period_ms=%u build=\"%s %s\"",
              APP_DEBUG_UART, CONTROL_PERIOD_MS, __DATE__, __TIME__);
        reply(id, "result=config ilimit_ma=%u trip_rpm=%.6g torque_limit_nm=%.6g samples=%u",
              MOTOR_RUN_ILIMIT_MA, (double)WHEEL_TRIP_SPEED_RPM, (double)MOTOR_TORQUE_LIMIT_NM, APP_DEBUG_SAMPLES);
        reply(id, "result=capabilities stream_formats=csv,bin binary_protocol=1,3 binary_frame_bytes=100,164 dynamic_version=2 config_version=%u moving=1 aux_frame_bytes=64 moving_bias_shadow=%u moving_reference=%u", APP_CONFIG_VERSION, (unsigned)APP_MOVING_BIAS_SHADOW_ENABLE, (unsigned)APP_MOVING_REFERENCE_ENABLE);
        reply(id, "result=capabilities identify=%u identify_schema=%u profiles=1..%u equilibrium=off,shadow,on lqr=off,shadow,on observer=off,shadow,on",
              (unsigned)APP_IDENTIFICATION_ENABLE, APP_IDENTIFICATION_ENABLE ? 6U : 0U,
              (unsigned)IDENT_PROFILE_MAX);
        break;
    case CMD_STATUS: case CMD_DETAIL: case CMD_PERF: {
        const app_balance_tuning_t *c=app_balance_current_tuning();
        app_control_margin_t m=app_control_margins();
        reply(id,"result=active dynamic=%u revision=%lu id=%08lx saved=%u",app_balance_dynamic_mode(),(unsigned long)app_config_revision(),(unsigned long)app_config_id(c),app_storage_has_saved());
        reply(id,"result=margin valid=%u rpm_pos=%.6g rpm_neg=%.6g nm_pos=%.6g nm_neg=%.6g",m.speed_valid,(double)m.speed_positive,(double)m.speed_negative,(double)m.command_positive,(double)m.command_negative);
        reply(id,"result=saturation base_ms=%lu base_total_ms=%lu final_ms=%lu final_total_ms=%lu",(unsigned long)m.base_continuous_ms,(unsigned long)m.base_total_ms,(unsigned long)m.final_continuous_ms,(unsigned long)m.final_total_ms);
        if (begin_job(cmd == CMD_STATUS ? JOB_STATUS : JOB_DETAIL, id)) {
            take_report(&output.report);
            if (cmd == CMD_PERF) output.stage = 5U; /* UART and timing rows only. */
        }
        break;
    }
    case CMD_PERF_RESET:
        app_capture_perf_reset();
        reply(id, "result=ok scope=timing");
        break;
    case CMD_CHECK:
        if (begin_job(JOB_CHECK, id)) app_control_check_start(&output.check);
        break;
    case CMD_INIT: control_reply(APP_OP_INIT, id, app_control_request_prepare()); break;
    case CMD_START: control_reply(APP_OP_START, id, app_control_request_balance(true)); break;
    case CMD_STOP: control_reply(APP_OP_STOP, id, app_control_request_balance(false)); break;
    case CMD_FAULT_CLEAR: control_reply(APP_OP_CLEAR, id, app_control_clear_fault()); break;
    case CMD_FAULT_SHOW:
        if (begin_job(JOB_FAULT, id)) {
            uint32_t mask = __get_PRIMASK(); __disable_irq();
            output.fault = first_fault;
            __set_PRIMASK(mask);
        }
        break;
    case CMD_FAULT_FORGET: {
        uint32_t mask = __get_PRIMASK(); __disable_irq();
        bool allowed = app_control_mode == APP_CONTROL_STOP && !app_fault_flags &&
                       !app_control_balance_requested() && !driver_motor_feedback[0].fault && driver_motor_stopped();
        if (allowed) first_fault.valid = false;
        __set_PRIMASK(mask);
        reply(id, allowed ? "result=ok" : "result=error code=STOP_AND_CLEAR_FIRST");
        break;
    }
    case CMD_LOG_SHOW:
        if (begin_job(JOB_LOG, id)) {
            uint32_t mask = __get_PRIMASK(); __disable_irq();
            output.log_cursor = history.next - history.count; output.log_end = history.next;
            __set_PRIMASK(mask);
        }
        break;
    case CMD_LOG_CLEAR: {
        uint32_t mask = __get_PRIMASK(); __disable_irq();
        history.count = 0U; history.overwritten = 0U; history.follow_cursor = history.next;
        __set_PRIMASK(mask);
        reply(id, "result=ok fault_record=retained"); break;
    }
    case CMD_FOLLOW_ON:
        history.following = true;
        { uint32_t mask = __get_PRIMASK(); __disable_irq(); history.follow_cursor = history.next; __set_PRIMASK(mask); }
        reply(id, "result=ok follow=on"); break;
    case CMD_FOLLOW_OFF: history.following = false; reply(id, "result=ok follow=off"); break;
    case CMD_LEVEL_INFO: case CMD_LEVEL_WARN: case CMD_LEVEL_ERROR:
        history.level = (level_t)(cmd - CMD_LEVEL_INFO); reply(id, "result=ok"); break;
    case CMD_CAPTURE_REAR: {
        bool ok = output.kind != JOB_CAPTURE && output.kind != JOB_STREAM && app_capture_rear_start();
        reply(id, ok ? "result=ok capture=rear sample_ms=10 source=can_cache" : "result=error code=CAPTURE_BUSY");
        break;
    }
    case CMD_CAPTURE_CONTROL: case CMD_CAPTURE_IMU: case CMD_CAPTURE_LONG: {
        bool ok = output.kind != JOB_CAPTURE && output.kind != JOB_STREAM && app_capture_start(cmd == CMD_CAPTURE_IMU,
                                cmd == CMD_CAPTURE_LONG ? APP_DEBUG_LONG_DIVIDER : 1U);
        reply(id, ok ? "result=ok capture=running" : "result=error code=CAPTURE_BUSY"); break;
    }
    case CMD_STREAM_100: case CMD_STREAM_250: case CMD_STREAM_500:
    case CMD_REAR_STREAM_50: case CMD_REAR_STREAM_100:
    case CMD_BIN_100: case CMD_BIN_250: case CMD_BIN_500: {
        bool rear = cmd == CMD_REAR_STREAM_50 || cmd == CMD_REAR_STREAM_100;
        bool bin = cmd >= CMD_BIN_100 && cmd <= CMD_BIN_500;
        unsigned rate_index = rear ? 0U : bin ? (unsigned)(cmd - CMD_BIN_100) : (unsigned)(cmd - CMD_STREAM_100);
        const uint32_t dividers[] = {APP_DEBUG_STREAM_100_DIVIDER,
            APP_DEBUG_STREAM_250_DIVIDER, APP_DEBUG_STREAM_500_DIVIDER};
        if (output.kind != JOB_NONE) {
            reply(id, "result=error code=OUTPUT_BUSY hint=output_cancel");
        } else if (!(rear ? app_capture_rear_stream_start(APP_DEBUG_STREAM_100_DIVIDER *
                            (cmd == CMD_REAR_STREAM_50 ? 2U : 1U)) :
                            app_capture_stream_start(dividers[rate_index]))) {
            reply(id, "result=error code=CAPTURE_BUSY");
        } else {
            if (bin) {
                memset(&binary, 0, sizeof(binary));
                binary.pending = true;
                output.kind = JOB_STREAM; output.id = id; output.stage = 0U;
                reply(id, "result=ok format=bin binary_protocol=1 frame_bytes=100");
            } else (void)begin_job(JOB_STREAM, id);
        }
        break;
    }
    case CMD_CAPTURE_STOP:
        app_capture_stop();
        if (app_capture_identification()) {
            app_identify_snapshot_t s=app_identify_snapshot();
            reply(id,"result=ok samples=%lu ident_phase=%u ident_reason=%u run_id=%lu",
                (unsigned long)app_capture_status().count,(unsigned)s.phase,(unsigned)s.reason,(unsigned long)s.run_id);
        } else reply(id, "result=ok samples=%lu", (unsigned long)app_capture_status().count);
        break;
    case CMD_CAPTURE_STATUS: {
        app_capture_status_t status = app_capture_status();
        static const char *const states[] = {"empty", "running", "ready", "streaming", "draining", "done"};
        reply(id, "result=ok state=%s samples=%lu capacity=%u queued=%lu dropped=%lu",
              states[status.state], (unsigned long)status.count, APP_DEBUG_SAMPLES,
              (unsigned long)status.queued, (unsigned long)status.dropped); break;
    }
    case CMD_CAPTURE_FETCH:
        if (app_capture_status().state != APP_CAPTURE_READY) reply(id, "result=error code=NO_FROZEN_CAPTURE");
        else if (begin_job(JOB_CAPTURE, id)) output.row = 0U;
        break;
    case CMD_CAPTURE_CLEAR:
        if (output.kind == JOB_CAPTURE || output.kind == JOB_STREAM) reply(id, "result=error code=OUTPUT_BUSY");
        else { app_capture_clear(); reply(id, "result=ok"); }
        break;
    case CMD_CANCEL:
        if (output.kind==JOB_REAR_TRACE) driver_motor_trace_cancel();
        if (binary.active) {
            if (!binary.finishing && (!binary.ending || binary.end[4] == 0U)) {
                app_capture_stop();
                app_capture_stream_end_binary(binary.end, output.id, true);
                app_capture_clear();
                binary.ending = true;
                reply(output.id, "result=cancelled");
            }
            reply(id, "result=ok");
            break; /* Complete framing before releasing the bulk output slot. */
        }
        binary.pending = false;
        if (output.kind == JOB_STREAM) app_capture_clear(); /* Aborted file has no normal footer. */
        if (output.kind != JOB_NONE) reply(output.id, "result=cancelled");
        output.kind = JOB_NONE; reply(id, "result=ok"); break;
    }
}

static bool input_transport_changed(const driver_uart_stats_t *uart)
{
    return uart->uart_errors != console.previous_uart.uart_errors ||
           uart->rx_dropped_bytes != console.previous_uart.rx_dropped_bytes;
}

static void input_corrupt(const driver_uart_stats_t *uart)
{
    if (uart->tx_aborts != console.previous_uart.tx_aborts) {
        event_push(EV_TX_ABORT, LOG_WARN, uart->tx_aborts, 0U);
        console.tx_resync = true;
    }
    console.length = 0U; console.discard = true;
    driver_uart_discard_rx();
    event_push(EV_UART, LOG_WARN, uart->uart_errors, uart->rx_dropped_bytes);
    reply(0U, "result=error code=RX_LOSS send=newline_then_command");
    console.previous_uart = *uart;
}

static void process_input(void)
{
    uint32_t now = HAL_GetTick();
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (input_transport_changed(&uart)) { input_corrupt(&uart); return; }
    if (uart.tx_aborts != console.previous_uart.tx_aborts) {
        event_push(EV_TX_ABORT, LOG_WARN, uart.tx_aborts, 0U);
        console.tx_resync = true;
    }
    console.previous_uart = uart;
    if (!uart.rx_running && (uint32_t)(now - console.recovery_ms) >= 1000U) {
        console.recovery_ms = now;
        (void)driver_uart_init();
    }
    if (console.length && (uint32_t)(now - console.input_ms) >= INPUT_TIMEOUT_MS) {
        console.length = 0U; console.discard = true;
        reply(0U, "result=error code=LINE_TIMEOUT");
    }
    uint8_t bytes[64];
    uint16_t n = driver_uart_read(bytes, sizeof(bytes));
    driver_uart_get_stats(&uart);
    if (input_transport_changed(&uart)) { input_corrupt(&uart); return; }
    for (uint16_t i = 0U; i < n; ++i) {
        uint8_t ch = bytes[i];
        if (ch == '\r' || ch == '\n') {
            if (console.discard) { console.discard = false; console.length = 0U; continue; }
            console.input[console.length] = '\0';
            /* A reception error during parsing must not turn a truncated
             * physical command into an executable command. */
            driver_uart_get_stats(&uart);
            if (input_transport_changed(&uart)) { input_corrupt(&uart); return; }
            dispatch(console.input); console.length = 0U;
        } else if (!console.discard) {
            if ((ch < 32U && ch != '\t') || ch > 126U || console.length == COMMAND_SIZE - 1U) {
                console.discard = true; console.length = 0U;
                reply(0U, "result=error code=INVALID_LINE");
            } else {
                console.input[console.length++] = (char)ch; console.input_ms = now;
            }
        }
    }
}

/* Public lifecycle: initialize once, then drain bounded work each loop. */
bool app_debug_init(void)
{
    memset(&binary, 0, sizeof(binary));
    initialized = true;
    output.kind = JOB_NONE;
    console.rejected = console.rejection_ms = 0U;
    console.head = console.tail = console.lost = 0U;
    history.next = history.count = history.overwritten = 0U;
    history.following = false; history.level = LOG_INFO;
    console.length = 0U; console.discard = false;
    console.tx_resync = false;
    first_fault = (fault_record_t){0};
    driver_uart_get_stats(&console.previous_uart);
    console.recovery_ms = HAL_GetTick();
    event_push(EV_BOOT, LOG_INFO, APP_DEBUG_UART, CONTROL_PERIOD_MS);
    return initialized;
}

static void binary_process(void)
{
    /* Suppress raw resync newlines; the next CRC frame provides resync. */
    console.tx_resync = false;
    if (!binary.began) {
        uint8_t begin[24];
        app_capture_stream_begin_binary(begin, output.id);
        if (binary_send(APP_CAPTURE_BINARY_BEGIN, begin, sizeof(begin))) binary.began = true;
        return;
    }
    if (binary.text_length) { binary_text_send(); return; }
    if (console.tail != console.head) {
        const char *text = console.replies[console.tail % REPLY_COUNT];
        binary_text(APP_CAPTURE_BINARY_REPLY, text, strlen(text));
        ++console.tail; /* Frozen copy now owns the reply until submitted. */
        binary_text_send();
        return;
    }
    if (console.lost) {
        int n = snprintf(output.line, sizeof(output.line),
            "# R id=0 result=error code=TX_BACKLOG dropped=%lu\r\n", (unsigned long)console.lost);
        binary_text(APP_CAPTURE_BINARY_REPLY, output.line, (size_t)n);
        console.lost = 0U;
        binary_text_send();
        return;
    }
    if (binary.ending) {
        if (app_capture_moving() && !binary.aux_end) {
            uint8_t frame[APP_CAPTURE_AUX_FRAME_SIZE];
            app_capture_aux_end(frame,binary.sequence);
            if (driver_uart_write(frame,sizeof(frame))) { ++binary.sequence; binary.aux_end=true; }
            return;
        }
        if (binary_send(APP_CAPTURE_BINARY_END, binary.end, sizeof(binary.end))) binary.finishing = true;
        return;
    }
    if (output.stage < APP_CAPTURE_HEADER_ROWS) {
        int n = app_capture_format_row(output.stage, output.line, sizeof(output.line));
        if (n > 0 && (size_t)n < sizeof(output.line)) {
            binary_text(APP_CAPTURE_BINARY_META, output.line, (size_t)n);
            ++output.stage;
            binary_text_send();
        }
        return;
    }
    if (app_capture_identification() && output.stage < APP_CAPTURE_HEADER_ROWS+2U) {
        int n=app_capture_identification_meta(output.stage-APP_CAPTURE_HEADER_ROWS,output.line,sizeof(output.line));
        if (n > 0 && (size_t)n < sizeof(output.line)) {
            binary_text(APP_CAPTURE_BINARY_META,output.line,(size_t)n);
            ++output.stage; binary_text_send();
        }
        return;
    }
#if APP_EQUILIBRIUM_ENABLE
#define APP_EQUILIBRIUM_CAPTURE_META "equilibrium=" APP_EQUILIBRIUM_ALGORITHM " equilibrium_hz=10 fast=" APP_FAST_ALGORITHM " fast_hz=10 fast_profile=config fast_limit_nm=0.6 fast_lead_profile=3 fast_lead_gain=0.5 fast_lead_hz=4 eq_jg=0.052483054085 eq_jwg=0.000143251770164 "
#else
#define APP_EQUILIBRIUM_CAPTURE_META ""
#endif
#if APP_MOMENTUM_ENABLE
#define APP_MOMENTUM_CAPTURE_META "momentum=" APP_MOMENTUM_ALGORITHM " momentum_hz=10 "
#else
#define APP_MOMENTUM_CAPTURE_META ""
#endif
    if (app_capture_moving() && !binary.moving_meta) {
#if APP_MOVING_REFERENCE_ENABLE
        const char *meta="# moving_v1 " APP_EQUILIBRIUM_CAPTURE_META APP_MOMENTUM_CAPTURE_META "main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable bias=two_turn_control_v3 bias_hz=10 bias_bucket_ms=40 bias_turns=2 bias_min_rpm=15 bias_max_rpm=60 bias_settle_ms=1000 bias_rate_gate_dps=2 bias_angle_gate_deg=0.75 bias_tracking_fraction=0.15 bias_tracking_floor_rpm=2 bias_stop_rpm=2 bias_stop_ms=1000 bias_actual_min_rpm=2 bias_max_window_s=10 bias_hold_fraction=0.25 bias_hold_floor_rpm=4\r\n";
#elif APP_MOVING_BIAS_SHADOW_ENABLE
        const char *meta="# moving_v1 " APP_EQUILIBRIUM_CAPTURE_META APP_MOMENTUM_CAPTURE_META "main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable bias=two_turn_shadow_v1 bias_hz=10 bias_bucket_ms=40 bias_turns=2 bias_min_rpm=15 bias_max_rpm=60 bias_settle_ms=1000\r\n";
#else
        const char *meta="# moving_v1 " APP_EQUILIBRIUM_CAPTURE_META APP_MOMENTUM_CAPTURE_META "main_hz=500 motion_hz=20 slow_hz=10 event_max_hz=10 aux_frame_bytes=64 rear_axis=foc_shaft steering=host_command actual_steering=unavailable\r\n";
#endif
        binary_text(APP_CAPTURE_BINARY_META,meta,strlen(meta));
        binary.moving_meta=true; binary_text_send(); return;
    }
    uint8_t aux[APP_CAPTURE_AUX_FRAME_SIZE];
    bool have_aux=app_capture_aux_peek(aux,binary.sequence);
    if (have_aux && (!binary.last_aux || !app_capture_status().queued)) {
        if (driver_uart_write(aux,sizeof(aux))) { ++binary.sequence; app_capture_aux_advance(); binary.last_aux=true; }
        return;
    }
    uint8_t sample[APP_CAPTURE_DYNAMIC_PAYLOAD_SIZE];
    if (app_capture_stream_peek_binary(sample)) {
        if (binary_send(APP_CAPTURE_BINARY_SAMPLE, sample, app_capture_binary_sample_bytes())) {
            app_capture_stream_advance(); binary.last_aux=false;
        }
    } else if (app_capture_status().state == APP_CAPTURE_DRAINING) {
        app_capture_stream_end_binary(binary.end, output.id, false);
        binary.ending = true;
    }
}

void app_debug_process(void)
{
    if (!initialized) return;
    driver_uart_process();
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (binary.finishing && !uart.tx_busy) {
        /* Release BEFORE parsing commands: the host may start a new capture
         * immediately after receiving END. An aborted END stays incomplete
         * on the host, but must not permanently lock the console. */
        memset(&binary, 0, sizeof(binary));
        app_capture_stream_finish();
        output.kind = JOB_NONE;
    }
    process_input();
    /* Summarize input floods at most once a second, preserving event history. */
    uint32_t now = HAL_GetTick();
    if (console.rejected && (uint32_t)(now - console.rejection_ms) >= 1000U) {
        event_push(EV_INPUT, LOG_WARN, console.rejected, 0U);
        console.rejected = 0U; console.rejection_ms = now;
    }
    driver_uart_get_stats(&uart);
    /* END may finish during process_input. Defer cleanup to the next entry
     * instead of submitting END twice in that completion window. */
    /* Prepare the next packet while the first is on wire. Stream cleanup
     * above still waits for every accepted packet, including END, to drain. */
    if (!driver_uart_can_write() || binary.finishing) return;
    if (binary.active) { binary_process(); return; }
    if (console.tx_resync) {
        if (driver_uart_puts("\r\n")) console.tx_resync = false;
        return;
    }
    if (console.tail != console.head) {
        if (driver_uart_puts(console.replies[console.tail % REPLY_COUNT])) ++console.tail;
        return;
    }
    if (console.lost) {
        int length = snprintf(output.line, sizeof(output.line), "# R id=0 result=error code=TX_BACKLOG dropped=%lu\r\n", (unsigned long)console.lost);
        if (send_line(length)) console.lost = 0U;
        return;
    }
    if (binary.pending) {
        /* All text replies, including startup ACK, finished before BEGIN. */
        binary.pending = false; binary.active = true;
        binary_process();
        return;
    }
    switch (output.kind) {
    case JOB_CONFIG:
        if(output.stage<APP_CONFIG_META_ROWS) {
            if(send_line(app_config_format(&output.config,output.config_revision,output.stage,output.line,sizeof(output.line)))) ++output.stage;
        } else finish_job();
        break;
    case JOB_FIELDS: case JOB_DIFF:
        if(output.stage<APP_CONFIG_FIELD_COUNT) {
            const app_config_field_t *f=&app_config_fields[output.stage];
            int n;
            if(output.kind==JOB_FIELDS) n=snprintf(output.line,sizeof(output.line),"# field %s unit=%s min=%.9g max=%.9g type=%s scope=%s\r\n",f->name,f->unit,(double)f->min,(double)f->max,f->integer ? "enum_integer" : "float",output.stage<21 ? "PID_actual_OFF_SHADOW_nominal_ON" : "common_or_dynamic");
            else n=snprintf(output.line,sizeof(output.line),"# diff %s active=%.9g draft=%.9g\r\n",f->name,(double)app_config_value(&output.config,output.stage),(double)app_config_value(&output.compare,output.stage));
            if(send_line(n)) ++output.stage;
        } else finish_job();
        break;
    case JOB_HELP:
        if (output.stage < sizeof(commands) / sizeof(commands[0])) {
            int length = snprintf(output.line, sizeof(output.line), "# H %s\r\n", commands[output.stage].name);
            if (send_line(length)) ++output.stage;
        } else finish_job();
        break;
    case JOB_STATUS:
        if (send_line(format_status(&output.report, output.stage)) && ++output.stage == 2U) finish_job();
        break;
    case JOB_DETAIL:
        if (send_line(format_report(&output.report, output.stage)) && ++output.stage == REPORT_ROWS) finish_job();
        break;
    case JOB_REAR_TRACE: rear_trace_process(); break;
    case JOB_FAULT: export_fault(); break;
    case JOB_CHECK: export_check(); break;
    case JOB_CAPTURE: {
        int length = app_capture_format_row(output.row, output.line, sizeof(output.line));
        if (length == 0) finish_job();
        else if (send_line(length)) ++output.row;
        break;
    }
    case JOB_STREAM: {
        unsigned header_rows = app_capture_stream_header_rows();
        if (output.stage < header_rows) {
            if (send_line(app_capture_format_row(output.stage, output.line, sizeof(output.line)))) ++output.stage;
        } else if (output.stage == header_rows) {
            int length = app_capture_stream_peek(output.line, sizeof(output.line));
            if (length > 0) {
                if (send_line(length)) app_capture_stream_advance();
            } else if (app_capture_status().state == APP_CAPTURE_DRAINING) {
                ++output.stage;
            }
        } else if (send_line(app_capture_format_row(output.stage - 1U, output.line, sizeof(output.line)))) {
            if (++output.stage == header_rows+3U) {
                app_capture_stream_finish();
                finish_job();
            }
        }
        break;
    }
    case JOB_LOG:
        if (emit_event(&output.log_cursor, output.log_end)) finish_job();
        break;
    default:
        if (history.following) {
            uint32_t mask = __get_PRIMASK(); __disable_irq(); uint32_t end = history.next; __set_PRIMASK(mask);
            (void)emit_event(&history.follow_cursor, end);
        }
        break;
    }
}
