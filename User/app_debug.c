#include "app_debug.h"
#include "app_balance.h"
#include "app_control.h"
#include "app_fault.h"
#include "config.h"
#include "driver_imu.h"
#include "driver_motor.h"
#include "driver_uart.h"
#include "main.h"

#include <stdio.h>

#ifndef APP_DEBUG_SAMPLES
#define APP_DEBUG_SAMPLES 512U
#endif
_Static_assert(APP_DEBUG_SAMPLES > 0U, "Debug capture must have storage");
_Static_assert(APP_DEBUG_LONG_DIVIDER > 0U, "Capture divider must be positive");

typedef struct {
    uint32_t tick, ms, cycles, period, work, imu_seq, imu_age, motor_age;
    uint32_t mode, faults, flags;
    float roll, rate, wheel_rpm, torque, roll_ref, rate_ref;
} debug_sample_t;
_Static_assert(sizeof(debug_sample_t) == 68U, "Update RAM budget if changed");

typedef enum { IDLE, CAPTURING, READY, EXPORTING } debug_phase_t;
static debug_sample_t samples[APP_DEBUG_SAMPLES];
static debug_sample_t pending;
static volatile debug_phase_t phase;
static volatile uint32_t count;
static bool initialized, imu_only, have_tick, have_imu;
static uint32_t tick, previous_cycles, start_cycles, last_imu_seq;
static uint32_t period_min, period_max, work_max, overruns, repeated, skipped;
static uint32_t exported;
static uint32_t sample_divider, divider_count;
static uint8_t header_stage;
static char line[DRIVER_UART_TX_CAPACITY];

bool app_debug_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* Do not reset CYCCNT: IMU publication uses the same free-running clock. */
    initialized = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
    phase = IDLE;
    return initialized;
}

static bool start_capture(bool new_imu_only, uint32_t divider)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!initialized || phase != IDLE) {
        __set_PRIMASK(mask);
        return false;
    }
    count = 0U;
    tick = 0U;
    sample_divider = divider;
    divider_count = 0U;
    imu_only = new_imu_only;
    have_tick = have_imu = false;
    period_min = UINT32_MAX;
    period_max = work_max = overruns = repeated = skipped = 0U;
    __DMB();
    phase = CAPTURING;
    __set_PRIMASK(mask);
    return true;
}

bool app_debug_start(bool new_imu_only)
{
    return start_capture(new_imu_only, 1U);
}

bool app_debug_start_long(void)
{
    return start_capture(false, APP_DEBUG_LONG_DIVIDER);
}

void app_debug_finish(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (phase == CAPTURING) {
        __DMB();
        phase = count != 0U ? READY : IDLE;
    }
    __set_PRIMASK(mask);
}

void app_debug_cancel(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    phase = IDLE;
    __set_PRIMASK(mask);
    /* An already submitted UART DMA packet may still finish. */
}

void app_debug_control_begin(void)
{
    /* Main-loop commands cannot run between begin/end in TIM7. No snapshots,
     * timestamps or balance debug writes when idle/ready/exporting. */
    if (!initialized || phase != CAPTURING) return;
    uint32_t now = DWT->CYCCNT;
    pending.tick = ++tick;
    pending.ms = HAL_GetTick();
    pending.cycles = now;
    pending.period = have_tick ? (uint32_t)(now - previous_cycles) : 0U;
    previous_cycles = now;
    have_tick = true;
    /* TIM7 priority 1 cannot be preempted by IMU/CAN publishers. */
    driver_imu_data_t imu = driver_imu_data;
    driver_motor_feedback_t motor = driver_motor_feedback[DRIVER_MOTOR_REACTION_WHEEL];
    pending.imu_seq = imu.sequence;
    pending.imu_age = imu.valid ? (uint32_t)(now - imu.publish_cycles) : UINT32_MAX;
    pending.motor_age = motor.valid ? (uint32_t)(pending.ms - motor.timestamp_ms) : UINT32_MAX;
    pending.roll = imu.roll_rad;
    pending.rate = imu.roll_rate_rad_s;
    pending.wheel_rpm = motor.speed_rpm;
    /* Bits 0/1: validity, 2/3: fresh, 4/5: motor enabled/fault.
     * Bit 6 means a new IMU frame in this capture; bit 7 controller ran. */
    pending.flags = (imu.valid ? 1U : 0U) | (motor.valid ? 2U : 0U) |
        ((imu.valid && (uint32_t)(pending.ms - imu.timestamp_ms) <= IMU_TIMEOUT_MS) ? 4U : 0U) |
        ((motor.valid && pending.motor_age <= MOTOR_TIMEOUT_MS) ? 8U : 0U) |
        (motor.enabled ? 16U : 0U) | (motor.fault ? 32U : 0U);
    app_balance_debug.valid = false;
    start_cycles = DWT->CYCCNT;
}

void app_debug_control_end(void)
{
    if (!initialized || phase != CAPTURING) return;
    pending.work = (uint32_t)(DWT->CYCCNT - start_cycles);
    if (pending.period != 0U) {
        if (pending.period < period_min) period_min = pending.period;
        if (pending.period > period_max) period_max = pending.period;
    }
    if (pending.work > work_max) work_max = pending.work;
    if (pending.work >= (SystemCoreClock / 1000U) * CONTROL_PERIOD_MS) ++overruns;
    bool new_imu = (pending.flags & 1U) && (!have_imu || pending.imu_seq != last_imu_seq);
    if (new_imu) {
        if (have_imu) skipped += (uint32_t)(pending.imu_seq - last_imu_seq) - 1U;
        last_imu_seq = pending.imu_seq;
        have_imu = true;
        pending.flags |= 64U;
    } else if (pending.flags & 1U) {
        ++repeated;
    }
    if (imu_only && !new_imu) return;
    /* Timing/IMU counters above still cover every control tick. Long mode
     * retains instantaneous snapshots, not averages or anti-aliased data. */
    if (divider_count != 0U) {
        --divider_count;
        return;
    }
    divider_count = sample_divider - 1U;
    pending.mode = (uint32_t)app_control_mode;
    pending.faults = app_fault_flags;
    pending.torque = app_control_torque_nm;
    pending.roll_ref = app_balance_debug.roll_ref_rad;
    pending.rate_ref = app_balance_debug.rate_ref_rad_s;
    if (app_balance_debug.valid) pending.flags |= 128U;
    samples[count] = pending;
    ++count;
    if (count == APP_DEBUG_SAMPLES) {
        __DMB();
        phase = READY;
    }
}

static bool send_line(int length)
{
    return length > 0 && (size_t)length < sizeof(line) &&
        driver_uart_write((const uint8_t *)line, (uint16_t)length);
}

void app_debug_process(void)
{
    uint8_t commands[16];
    uint16_t n = driver_uart_read(commands, sizeof(commands));
    for (uint16_t i = 0U; i < n; ++i) {
        switch (commands[i]) {
        case 'i': (void)app_debug_start(true); break;
        case 'c': (void)app_debug_start(false); break;
        case 'l': (void)app_debug_start_long(); break;
        case 's': app_debug_finish(); break;
        case 'x': app_debug_cancel(); break;
        default: break;
        }
    }
    if (phase == READY) {
        __DMB();
        exported = 0U;
        header_stage = 0U;
        phase = EXPORTING;
    }
    if (phase != EXPORTING) return;
    driver_uart_stats_t uart;
    driver_uart_get_stats(&uart);
    if (uart.tx_busy) return;
    if (header_stage == 0U) {
        int length = snprintf(line, sizeof(line),
            "# debug_v1 clock_hz=%lu samples=%lu imu_only=%u divider=%lu control_period_ms=%lu period_min_cycles=%lu period_max_cycles=%lu work_max_cycles=%lu overruns=%lu repeated=%lu skipped=%lu uart_errors=%lu tx_aborts=%lu rx_dropped=%lu\r\n",
            (unsigned long)SystemCoreClock, (unsigned long)count, imu_only ? 1U : 0U,
            (unsigned long)sample_divider, (unsigned long)CONTROL_PERIOD_MS,
            (unsigned long)(period_min == UINT32_MAX ? 0U : period_min),
            (unsigned long)period_max, (unsigned long)work_max, (unsigned long)overruns,
            (unsigned long)repeated, (unsigned long)skipped,
            (unsigned long)uart.uart_errors, (unsigned long)uart.tx_aborts,
            (unsigned long)uart.rx_dropped_bytes);
        if (send_line(length)) ++header_stage;
        return;
    }
    if (header_stage == 1U) {
        if (driver_uart_puts("tick,ms,cycles,period_cycles,work_cycles,imu_seq,imu_age_cycles,motor_age_ms,mode,faults,flags,roll_rad,rate_rad_s,wheel_rpm,torque_cmd_nm,roll_ref_rad,rate_ref_rad_s\r\n")) ++header_stage;
        return;
    }
    if (exported < count) {
        const debug_sample_t *s = &samples[exported];
        int length = snprintf(line, sizeof(line),
            "%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\r\n",
            (unsigned long)s->tick, (unsigned long)s->ms, (unsigned long)s->cycles,
            (unsigned long)s->period, (unsigned long)s->work, (unsigned long)s->imu_seq,
            (unsigned long)s->imu_age, (unsigned long)s->motor_age,
            (unsigned long)s->mode, (unsigned long)s->faults, (unsigned long)s->flags,
            (double)s->roll, (double)s->rate, (double)s->wheel_rpm, (double)s->torque,
            (double)s->roll_ref, (double)s->rate_ref);
        if (send_line(length)) ++exported;
    } else if (driver_uart_puts("# end\r\n")) {
        phase = IDLE;
    }
}
