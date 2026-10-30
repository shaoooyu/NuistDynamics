#include "app_capture.h"
#include "app_balance.h"
#include "app_control.h"
#include "app_debug.h"
#include "app_fault.h"
#include "config.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_uart.h"
#include "main.h"
#include <stdio.h>

_Static_assert(APP_DEBUG_SAMPLES > 0U, "Capture must have storage");
_Static_assert(APP_DEBUG_LONG_DIVIDER > 0U, "Capture divider must be positive");

typedef struct {
    uint32_t tick, ms, cycles, period, work, imu_seq, imu_age, motor_age;
    uint32_t mode, faults, flags;
    float roll, rate, wheel_rpm, torque, roll_ref, rate_ref;
    int16_t iq_cmd, iq, id;
    uint16_t foc_status, ilimit, tx_seq, ack_seq;
    uint8_t motor_state, setup_op, setup_result, init_phase;
    uint32_t tx_count, rx_count, tx_fail, can_errors;
} debug_sample_t;
_Static_assert(sizeof(debug_sample_t) == 104U, "Update RAM budget if changed");


/* Recorder state: written by TIM7, commands synchronize through PRIMASK. */
static struct {
    debug_sample_t samples[APP_DEBUG_SAMPLES], pending;
    volatile app_capture_state_t phase;
    volatile uint32_t count;
    bool imu_only, have_tick, have_imu;
    uint32_t tick, previous_cycles, start_cycles, last_imu_seq;
    uint32_t period_min, period_max, work_max, overruns, repeated, skipped;
    uint32_t sample_divider, divider_count;
    app_balance_tuning_t tuning;
} capture;

static bool initialized;

static void snapshot_motor(debug_sample_t *s)
{
    driver_motor_feedback_t motor = driver_motor_feedback[0];
    driver_motor_protocol_feedback_t foc = driver_motor_protocol_feedback[0];
    s->motor_age = motor.valid ? (uint32_t)(HAL_GetTick() - motor.timestamp_ms) : UINT32_MAX;
    s->wheel_rpm = motor.speed_rpm;
    s->flags = (s->flags & ~58U) | (motor.valid ? 2U : 0U) |
        ((motor.valid && s->motor_age <= MOTOR_TIMEOUT_MS) ? 8U : 0U) |
        (motor.enabled ? 16U : 0U) | (motor.fault ? 32U : 0U);
    s->iq_cmd = driver_motor_diag.last_control_iq_ma;
    s->tx_seq = driver_motor_diag.last_control_sequence;
    s->iq = foc.iq_ma; s->id = foc.id_ma;
    s->foc_status = foc.status; s->ilimit = foc.ilimit_ma;
    s->ack_seq = foc.applied_control_sequence;
    s->motor_state = (uint8_t)driver_motor_diag.setup_state;
    s->setup_op = foc.setup_operation; s->setup_result = foc.setup_result;
    s->init_phase = foc.init_phase;
    s->tx_count = driver_motor_diag.tx_control;
    s->rx_count = driver_motor_diag.rx_valid;
    s->tx_fail = driver_motor_diag.tx_fail;
    s->can_errors = driver_motor_diag.can_errors;
}

bool app_capture_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    initialized = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
    capture.phase = APP_CAPTURE_EMPTY;
    capture.count = 0U;
    return initialized;
}

app_capture_status_t app_capture_status(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    app_capture_status_t status = {capture.phase, capture.count};
    __set_PRIMASK(mask);
    return status;
}

/* Existing finite recorder: start/freeze in main, sample only in TIM7. */
bool app_capture_start(bool new_imu_only, uint32_t divider)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!initialized || divider == 0U || capture.phase == APP_CAPTURE_RUNNING) {
        __set_PRIMASK(mask);
        return false;
    }
    capture.count = 0U;
    capture.tick = 0U;
    capture.sample_divider = divider;
    capture.divider_count = 0U;
    capture.imu_only = new_imu_only;
    capture.have_tick = capture.have_imu = false;
    capture.period_min = UINT32_MAX;
    capture.period_max = capture.work_max = capture.overruns = capture.repeated = capture.skipped = 0U;
    capture.tuning = *app_balance_current_tuning();
    __DMB();
    capture.phase = APP_CAPTURE_RUNNING;
    __set_PRIMASK(mask);
    return true;
}

void app_capture_stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (capture.phase == APP_CAPTURE_RUNNING) {
        __DMB();
        capture.phase = capture.count != 0U ? APP_CAPTURE_READY : APP_CAPTURE_EMPTY;
    }
    __set_PRIMASK(mask);
}

void app_capture_clear(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    capture.phase = APP_CAPTURE_EMPTY;
    capture.count = 0U;
    __set_PRIMASK(mask);
    /* An already submitted UART DMA packet may still finish. */
}

void app_capture_control_begin(void)
{
    /* Main-loop commands cannot run between begin/end in TIM7. No snapshots,
     * timestamps or balance debug writes when idle/ready/exporting. */
    if (!initialized || capture.phase != APP_CAPTURE_RUNNING) return;
    uint32_t now = DWT->CYCCNT;
    capture.pending.tick = ++capture.tick;
    capture.pending.ms = HAL_GetTick();
    capture.pending.cycles = now;
    capture.pending.period = capture.have_tick ? (uint32_t)(now - capture.previous_cycles) : 0U;
    capture.previous_cycles = now;
    capture.have_tick = true;
    /* TIM7 priority 1 cannot be preempted by IMU/CAN publishers. */
    driver_imu_data_t imu = driver_imu_data;
    capture.pending.imu_seq = imu.sequence;
    capture.pending.imu_age = imu.valid ? (uint32_t)(now - imu.publish_cycles) : UINT32_MAX;
    capture.pending.roll = imu.roll_rad;
    capture.pending.rate = imu.roll_rate_rad_s;
    /* Bits 0/1: validity, 2/3: fresh, 4/5: motor enabled/fault.
     * Bit 6 means a new IMU frame in this capture; bit 7 controller ran. */
    capture.pending.flags = (imu.valid ? 1U : 0U) |
        ((imu.valid && (uint32_t)(capture.pending.ms - imu.timestamp_ms) <= IMU_TIMEOUT_MS) ? 4U : 0U);
    app_balance_debug.valid = false;
    capture.start_cycles = DWT->CYCCNT;
}

void app_capture_control_end(void)
{
    if (!initialized || capture.phase != APP_CAPTURE_RUNNING) return;
    capture.pending.work = (uint32_t)(DWT->CYCCNT - capture.start_cycles);
    if (capture.pending.period != 0U) {
        if (capture.pending.period < capture.period_min) capture.period_min = capture.pending.period;
        if (capture.pending.period > capture.period_max) capture.period_max = capture.pending.period;
    }
    if (capture.pending.work > capture.work_max) capture.work_max = capture.pending.work;
    if (capture.pending.work >= (SystemCoreClock / 1000U) * CONTROL_PERIOD_MS) ++capture.overruns;
    bool new_imu = (capture.pending.flags & 1U) && (!capture.have_imu || capture.pending.imu_seq != capture.last_imu_seq);
    if (new_imu) {
        if (capture.have_imu) capture.skipped += (uint32_t)(capture.pending.imu_seq - capture.last_imu_seq) - 1U;
        capture.last_imu_seq = capture.pending.imu_seq;
        capture.have_imu = true;
        capture.pending.flags |= 64U;
    } else if (capture.pending.flags & 1U) {
        ++capture.repeated;
    }
    if (capture.imu_only && !new_imu) return;
    /* Timing/IMU counters above still cover every control tick. Long mode
     * retains instantaneous snapshots, not averages or anti-aliased data. */
    if (capture.divider_count != 0U) {
        --capture.divider_count;
        return;
    }
    capture.divider_count = capture.sample_divider - 1U;
    capture.pending.mode = (uint32_t)app_control_mode;
    capture.pending.faults = app_fault_flags;
    capture.pending.torque = app_control_torque_nm;
    capture.pending.roll_ref = app_balance_debug.roll_ref_rad;
    capture.pending.rate_ref = app_balance_debug.rate_ref_rad_s;
    if (app_balance_debug.valid) capture.pending.flags |= 128U;
    snapshot_motor(&capture.pending);
    capture.samples[capture.count] = capture.pending;
    ++capture.count;
    if (capture.count == APP_DEBUG_SAMPLES) {
        __DMB();
        capture.phase = APP_CAPTURE_READY;
        app_debug_capture_ready(capture.count);
    }
}

int app_capture_format_row(uint32_t row, char *line, size_t capacity)
{
    if (capture.phase != APP_CAPTURE_READY || row > capture.count + 4U) return 0;
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (row == 0U) {
        int length = snprintf(line, capacity,
            "# debug_v2 clock_hz=%lu samples=%lu imu_only=%u divider=%lu control_period_ms=%lu period_min_cycles=%lu period_max_cycles=%lu work_max_cycles=%lu overruns=%lu repeated=%lu skipped=%lu uart_errors=%lu tx_aborts=%lu rx_dropped=%lu\r\n",
            (unsigned long)SystemCoreClock, (unsigned long)capture.count, capture.imu_only ? 1U : 0U,
            (unsigned long)capture.sample_divider, (unsigned long)CONTROL_PERIOD_MS,
            (unsigned long)(capture.period_min == UINT32_MAX ? 0U : capture.period_min),
            (unsigned long)capture.period_max, (unsigned long)capture.work_max, (unsigned long)capture.overruns,
            (unsigned long)capture.repeated, (unsigned long)capture.skipped,
            (unsigned long)uart.uart_errors, (unsigned long)uart.tx_aborts,
            (unsigned long)uart.rx_dropped_bytes);
        return length;
    }
    if (row == 1U) {
        int length = snprintf(line, capacity,
            "# motor_config reaction_sign=%d iq_ma_per_nm=%.9g ilimit_ma=%u slew_ma_s=%lu arm_deg=%.6g fall_deg=%.6g arm_rpm=%.6g trip_rpm=%.6g\r\n",
            MOTOR_REACTION_SIGN, (double)MOTOR_IQ_MA_PER_NM, (unsigned)MOTOR_RUN_ILIMIT_MA,
            (unsigned long)MOTOR_IQ_SLEW_MA_S, (double)BALANCE_ARM_ROLL_RAD * 57.2957795,
            (double)BALANCE_FALL_ROLL_RAD * 57.2957795, (double)WHEEL_ARM_SPEED_RPM,
            (double)WHEEL_TRIP_SPEED_RPM);
        return length;
    }
    if (row == 2U) {
        const app_balance_tuning_t *t = &capture.tuning;
        int length = snprintf(line, capacity,
            "# tuning speed_kp=%.9g speed_ki=%.9g speed_kd=%.9g speed_limit_rad=%.9g roll_kp=%.9g roll_ki=%.9g roll_kd=%.9g roll_limit_rad_s=%.9g rate_kp=%.9g rate_ki=%.9g rate_kd=%.9g rate_limit_nm=%.9g upright_rad=%.9g ref_limit_rad=%.9g\r\n",
            (double)t->loop[0].kp, (double)t->loop[0].ki, (double)t->loop[0].kd, (double)t->loop[0].output_limit,
            (double)t->loop[1].kp, (double)t->loop[1].ki, (double)t->loop[1].kd, (double)t->loop[1].output_limit,
            (double)t->loop[2].kp, (double)t->loop[2].ki, (double)t->loop[2].kd, (double)t->loop[2].output_limit,
            (double)t->upright_rad, (double)t->roll_reference_limit_rad);
        return length;
    }
    if (row == 3U) {
        return snprintf(line, capacity, "tick,ms,cycles,period_cycles,work_cycles,imu_seq,imu_age_cycles,motor_age_ms,mode,faults,flags,roll_rad,rate_rad_s,wheel_rpm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s,iq_cmd_ma,iq_ma,id_ma,foc_status,ilimit_ma,tx_seq,ack_seq,motor_state,setup_op,setup_result,init_phase,tx_control,rx_valid,tx_fail,can_errors\r\n");
    }
    if (row < capture.count + 4U) {
        const debug_sample_t *s = &capture.samples[row - 4U];
        int length = snprintf(line, capacity,
            "%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu\r\n",
            (unsigned long)s->tick, (unsigned long)s->ms, (unsigned long)s->cycles,
            (unsigned long)s->period, (unsigned long)s->work, (unsigned long)s->imu_seq,
            (unsigned long)s->imu_age, (unsigned long)s->motor_age,
            (unsigned long)s->mode, (unsigned long)s->faults, (unsigned long)s->flags,
            (double)s->roll, (double)s->rate, (double)s->wheel_rpm, (double)s->torque,
            (double)s->roll_ref, (double)s->rate_ref,
            (int)s->iq_cmd, (int)s->iq, (int)s->id, (unsigned)s->foc_status,
            (unsigned)s->ilimit, (unsigned)s->tx_seq, (unsigned)s->ack_seq,
            (unsigned)s->motor_state, (unsigned)s->setup_op, (unsigned)s->setup_result,
            (unsigned)s->init_phase, (unsigned long)s->tx_count, (unsigned long)s->rx_count,
            (unsigned long)s->tx_fail, (unsigned long)s->can_errors);
        return length;
    }
    return snprintf(line, capacity, "# end\r\n");
}
